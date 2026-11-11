"""Inherit only the selected host inference provider and reusable credentials."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import re
import tomllib
from typing import Any
from urllib.parse import urlsplit

from ..config import RunConfig


def private_write(path: Path, text: str) -> None:
    """Create a new owner-only file without following an existing symlink."""
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
        stream.write(text)


def _toml(document: Mapping[str, Any], prefix: tuple[str, ...] = ()) -> str:
    """Serialize the small JSON-shaped provider allowlist to TOML."""
    lines = ["[" + ".".join(json.dumps(key) for key in prefix) + "]"] if prefix else []
    for key, value in document.items():
        if not isinstance(value, dict):
            if not isinstance(value, (str, bool, int, float, list)):
                raise ValueError("Unsupported value in selected provider configuration")
            lines.append(f"{json.dumps(key)} = {json.dumps(value, ensure_ascii=False, allow_nan=False)}")
    for key, value in document.items():
        if isinstance(value, dict):
            lines.append(_toml(value, (*prefix, key)))
    return "\n".join(lines) + "\n"


def _strings(value: Any) -> list[str]:
    """Collect credential values for log filtering without retaining raw host configuration."""
    if isinstance(value, str):
        return [value] if value else []
    if isinstance(value, dict):
        return [text for child in value.values() for text in _strings(child)]
    if isinstance(value, list):
        return [text for child in value for text in _strings(child)]
    return []


@dataclass(frozen=True)
class AgentAuth:
    """Private launch inputs; metadata deliberately excludes credential values."""

    provider: str
    destinations: frozenset[tuple[str, int]]
    source: str
    environment: dict[str, str] = field(repr=False)
    secrets: tuple[str, ...] = field(repr=False)

    def metadata(self) -> dict[str, Any]:
        """Return only safe provider and authentication source descriptions."""
        return {"provider": self.provider, "authentication_source": self.source,
                "https_destinations": [f"{host}:{port}" for host, port in sorted(self.destinations)],
                "credential_environment_names": sorted(self.environment)}


def prepare_auth(
    config: RunConfig, state: Path, *, environment: Mapping[str, str] | None = None,
) -> AgentAuth:
    """Generate fresh file-backed state from CODEX_HOME, never modifying host files."""
    env = dict(os.environ if environment is None else environment)
    home = Path(env.get("CODEX_HOME", str(Path.home() / ".codex"))).expanduser()
    try:
        host = tomllib.loads((home / "config.toml").read_text(encoding="utf-8"))
    except FileNotFoundError:
        host = {}
    except (OSError, ValueError):
        raise ValueError("Cannot read host Codex config.toml; check its permissions and TOML syntax") from None
    provider_id = host.get("model_provider", "openai")
    if not isinstance(provider_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", provider_id):
        raise ValueError("Unsupported host Codex model_provider identifier")
    providers = host.get("model_providers", {})
    if not isinstance(providers, dict):
        raise ValueError("Host model_providers must be a TOML table")
    provider = providers.get(provider_id, {})
    if not isinstance(provider, dict):
        raise ValueError("Selected host provider must be a TOML table")
    if provider_id in {"ollama", "lmstudio"}:
        raise ValueError("Local model providers are unsupported by the HTTPS inference gateway")
    if "auth" in provider:
        raise ValueError("Command-backed provider credentials cannot be inherited; use a provider environment key or bearer token")
    allowed_fields = {
        "name", "base_url", "wire_api", "env_key", "experimental_bearer_token",
        "requires_openai_auth", "http_headers", "env_http_headers", "query_params",
        "request_max_retries", "stream_max_retries", "stream_idle_timeout_ms",
        "supports_websockets", "websocket_connect_timeout_ms",
    }
    selected = {key: value for key, value in provider.items() if key in allowed_fields}
    for name in ("name", "base_url", "wire_api", "env_key", "experimental_bearer_token"):
        if name in selected and (not isinstance(selected[name], str) or not selected[name]):
            raise ValueError(f"Provider {name} must be a nonempty string")
    if "requires_openai_auth" in selected and type(selected["requires_openai_auth"]) is not bool:
        raise ValueError("Provider requires_openai_auth must be a boolean")
    for name in ("http_headers", "env_http_headers", "query_params"):
        value = selected.get(name, {})
        if not isinstance(value, dict) or any(not isinstance(key, str) or not isinstance(item, str)
                                              for key, item in value.items()):
            raise ValueError(f"Provider {name} must be a string-to-string table")
    if provider_id == "openai":
        # Built-in IDs cannot be overridden by a custom provider table.
        if selected:
            raise ValueError("The built-in OpenAI provider cannot be overridden; select a custom provider ID")
        destinations = frozenset((host, 443) for host in ("api.openai.com", "chatgpt.com", "auth.openai.com"))
    else:
        try:
            endpoint = urlsplit(selected.get("base_url", ""))
            hostname = endpoint.hostname
            if (endpoint.scheme != "https" or not hostname or endpoint.port not in (None, 443)
                    or endpoint.username is not None or endpoint.password is not None
                    or endpoint.query or endpoint.fragment
                    or not re.fullmatch(r"[A-Za-z0-9.-]+", hostname)):
                raise ValueError
        except (TypeError, ValueError):
            raise ValueError("Custom provider requires an HTTPS base_url on port 443 without URL credentials, query, or fragment") from None
        destinations = frozenset({(hostname.lower(), 443)})
        selected.setdefault("name", provider_id)
        if selected.get("wire_api", "responses") != "responses":
            raise ValueError("Only the Responses provider wire protocol is supported")

    forwarded: dict[str, str] = {}
    headers = selected.get("env_http_headers", {})
    if not isinstance(headers, dict):
        raise ValueError("Provider env_http_headers must be a header-to-environment table")
    for name in [*headers.values(), *([selected["env_key"]] if "env_key" in selected else [])]:
        if (not isinstance(name, str) or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name)
                or name in {"HOME", "PATH", "CODEX_HOME", "PYTHONPATH", "PYTHONHOME"}
                or name.startswith(("LD_", "DYLD_")) or name.lower().endswith("proxy")):
            raise ValueError("Provider references an unsupported credential environment variable name")
        if not env.get(name):
            raise ValueError(f"Required provider credential environment variable is unavailable: {name}")
        forwarded[name] = env[name]
    if (provider_id == "openai" or selected.get("requires_openai_auth", False)) and env.get("CODEX_API_KEY"):
        forwarded["CODEX_API_KEY"] = env["CODEX_API_KEY"]

    auth_path = config.auth_file or home / "auth.json"
    auth_text: str | None = None
    auth: dict[str, Any] = {}
    try:
        auth_text = auth_path.read_text(encoding="utf-8")
        auth = json.loads(auth_text)
        if not isinstance(auth, dict):
            raise ValueError
    except FileNotFoundError:
        if config.auth_file is not None:
            raise ValueError("The explicit --auth-file is unavailable") from None
    except (OSError, ValueError):
        raise ValueError("Cannot read reusable Codex auth.json credentials") from None
    has_file_credentials = bool(auth.get("OPENAI_API_KEY") or
                                isinstance(auth.get("tokens"), dict) and auth["tokens"].get("access_token"))
    requires_login = provider_id == "openai" or selected.get("requires_openai_auth", False)
    direct = bool(selected.get("experimental_bearer_token") or selected.get("env_key") or
                  selected.get("http_headers") or headers or forwarded.get("CODEX_API_KEY"))
    if requires_login and not (has_file_credentials or forwarded.get("CODEX_API_KEY")):
        raise ValueError("Host login has no reusable file credentials or CODEX_API_KEY; keyring-only and ephemeral login are unsupported. Supply --auth-file")
    if not requires_login and not (direct or has_file_credentials):
        raise ValueError("Selected provider has no reusable credentials; configure its environment key, headers, or bearer token")
    if not requires_login and not direct and has_file_credentials:
        selected["requires_openai_auth"] = True
    generated: dict[str, Any] = {
        "model_provider": provider_id, "model": config.model,
        "model_reasoning_effort": config.reasoning_effort, "cli_auth_credentials_store": "file",
        "approval_policy": "never", "sandbox_mode": "danger-full-access", "web_search": "disabled",
        "check_for_update_on_startup": False, "history": {"persistence": "none"},
        "shell_environment_policy": {"inherit": "all"},
    }
    if provider_id != "openai":
        generated["model_providers"] = {provider_id: selected}
    state.mkdir(mode=0o700, parents=True, exist_ok=True)
    state.chmod(0o700)
    if any(state.iterdir()):
        raise ValueError("Agent state must be empty before authentication setup")
    text = _toml(generated)
    tomllib.loads(text)
    private_write(state / "config.toml", text)
    if auth_text is not None:
        private_write(state / "auth.json", auth_text)
    if forwarded:
        # Pass credential values through private mounted state, never Bubblewrap argv.
        private_write(state / "credential-env.json", json.dumps(forwarded) + "\n")
    sources = []
    if auth_text is not None:
        sources.append("override-file" if config.auth_file else "host-file")
    if forwarded:
        sources.append("provider-environment")
    if selected.get("experimental_bearer_token") or selected.get("http_headers"):
        sources.append("provider-config")
    secrets = _strings(auth) + list(forwarded.values())
    for key in ("experimental_bearer_token", "http_headers", "query_params"):
        secrets.extend(_strings(selected.get(key)))
    return AgentAuth(provider_id, destinations, "+".join(sources), forwarded, tuple(set(secrets)))

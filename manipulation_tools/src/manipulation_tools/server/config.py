"""Explicit, config-relative paths shared by setup and the future runtime."""

from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Paths:
    data_dir: Path
    curobo: Path
    graspgenx: Path
    gloria_source: Path


def load_paths(config: Path) -> Paths:
    import yaml

    config = config.expanduser().resolve()
    document = yaml.safe_load(config.read_text(encoding="utf-8"))
    if not isinstance(document, dict) or ("paths" not in document or set(document) - {"paths", "runtime"}):
        raise ValueError("configuration requires paths and optional runtime mappings")
    load_runtime(config)
    values = document["paths"]
    keys = set(Paths.__dataclass_fields__)
    if not isinstance(values, dict) or set(values) != keys:
        raise ValueError(f"paths must contain exactly: {', '.join(sorted(keys))}")
    resolved = {}
    for name, value in values.items():
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f"paths.{name} must be a nonempty path string")
        path = Path(value).expanduser()
        resolved[name] = (config.parent / path).resolve()
    return Paths(**resolved)


@dataclass(frozen=True)
class Runtime:
    host: str = '127.0.0.1'
    port: int = 8765
    device: int = 0
    queue_capacity: int = 8
    deadline_seconds: int = 120
    input_bytes: int = 2097152
    solver_cache: int = 2
    sampler_cache: int = 2
    shutdown_seconds: int = 5


def load_runtime(config: Path) -> Runtime:
    import yaml
    document = yaml.safe_load(config.read_text())
    values = document.get('runtime', {})
    if not isinstance(values, dict) or set(values) - set(Runtime.__dataclass_fields__):
        raise ValueError('unknown runtime settings')
    runtime = Runtime(**values)
    for name in Runtime.__dataclass_fields__:
        value = getattr(runtime, name)
        if name == 'host':
            if value not in ('127.0.0.1', 'localhost', '::1'):
                raise ValueError('v1 is a loopback-only service')
        elif type(value) is not int or value < (0 if name == 'device' else 1):
            raise ValueError(f'runtime.{name} must be a positive integer (device may be zero)')
    if runtime.port > 65535 or runtime.deadline_seconds > 300:
        raise ValueError('port or deadline out of range')
    return runtime

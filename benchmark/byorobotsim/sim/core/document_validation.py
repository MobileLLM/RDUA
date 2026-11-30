"""Shared YAML loading and schema validation for simulation documents."""

from __future__ import annotations

from functools import lru_cache
import math
from pathlib import Path
from typing import Any, Mapping

import yaml
from jsonschema import Draft202012Validator
from jsonschema.exceptions import ValidationError, best_match


_SCHEMA_DIRECTORY = Path(__file__).resolve().parents[2] / "schemas"


class DocumentValidationError(ValueError):
    """Report one invalid document location with a clear source and path."""


def load_validated_document(path: str | Path, *, schema_name: str) -> Mapping[str, Any]:
    """Load a YAML object from a path and validate it against one bundled schema."""
    source = Path(path)
    if source.suffix not in {".yaml", ".yml"}:
        raise DocumentValidationError(f"Document must use a YAML extension: {source}")
    try:
        data = yaml.safe_load(source.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise DocumentValidationError(f"Document does not exist: {source}") from None
    except yaml.YAMLError as exc:
        mark = getattr(exc, "problem_mark", None)
        location = "" if mark is None else f":{mark.line + 1}:{mark.column + 1}"
        message = getattr(exc, "problem", str(exc))
        raise DocumentValidationError(f"{source}{location}: invalid YAML: {message}") from None
    versioned_schema = _select_versioned_schema(data, schema_name, source)
    return validate_document(data, schema_name=versioned_schema, source=source)


def validate_document(
    data: Any,
    *,
    schema_name: str,
    source: str | Path = "document",
) -> Mapping[str, Any]:
    """Validate one in-memory YAML object against a bundled document schema."""
    label = str(source)
    if not isinstance(data, Mapping):
        raise DocumentValidationError(f"{label}: document root must be an object")
    _require_finite_numbers(data, label)
    error = best_match(_schema_validator(schema_name).iter_errors(data))
    if error is not None:
        raise DocumentValidationError(_format_schema_error(label, error))
    return data


def _select_versioned_schema(
    data: Any, schema_name: str, source: str | Path
) -> str:
    """Select the correct versioned schema based on document schema_version."""
    if not isinstance(data, Mapping):
        return schema_name

    version = data.get("schema_version", "1.0")
    if version == "1.0":
        return schema_name

    # Map base schema names to versioned variants
    base_name = schema_name.replace(".schema.yaml", "")
    versioned_name = f"{base_name}.schema.v{version.replace('.', '')}.yaml"

    # Check if versioned schema exists
    versioned_path = _SCHEMA_DIRECTORY / versioned_name
    if versioned_path.exists():
        return versioned_name

    # If versioned schema doesn't exist, try the base schema (it might support multiple versions)
    base_path = _SCHEMA_DIRECTORY / schema_name
    if base_path.exists():
        return schema_name

    raise DocumentValidationError(
        f"{source}: schema_version '{version}' is not supported for {schema_name}"
    )


@lru_cache(maxsize=None)
def _schema_validator(schema_name: str) -> Draft202012Validator:
    """Load and cache one YAML-formatted Draft 2020-12 schema."""
    schema_path = _SCHEMA_DIRECTORY / schema_name
    try:
        raw_schema = yaml.safe_load(schema_path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise RuntimeError(f"Bundled document schema does not exist: {schema_path}") from None
    Draft202012Validator.check_schema(raw_schema)
    return Draft202012Validator(raw_schema)


def _require_finite_numbers(value: Any, path: str) -> None:
    """Reject YAML NaN and infinity values before schema validation."""
    if isinstance(value, float) and not math.isfinite(value):
        raise DocumentValidationError(f"{path}: number must be finite")
    if isinstance(value, Mapping):
        for key, item in value.items():
            _require_finite_numbers(item, f"{path}.{key}")
    elif isinstance(value, list):
        for index, item in enumerate(value):
            _require_finite_numbers(item, f"{path}[{index}]")


def _format_schema_error(source: str, error: ValidationError) -> str:
    """Render the selected schema error using a readable document path."""
    path = "".join(
        f"[{item}]" if isinstance(item, int) else f".{item}"
        for item in error.absolute_path
    ).lstrip(".")
    location = source if not path else f"{source}: {path}"
    return f"{location}: {error.message}"


__all__ = ["DocumentValidationError", "load_validated_document", "validate_document"]

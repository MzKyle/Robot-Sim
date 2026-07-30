"""Canonical JSON Schema validation for robot_sim-owned configuration."""

from __future__ import annotations

import json
from pathlib import Path
import re
from typing import Any, Mapping, Sequence


SCHEMA_VERSION = 3


def validate_config_schema(
    raw: Mapping[str, Any],
    schema_path: Path | str,
    kind: str,
    path: Path | str,
) -> None:
    """Validate one mapping against an explicitly owned schema file.

    The caller owns schema discovery. This module owns version/kind checks,
    Draft 2020-12 validation, fallback validation, and error formatting.
    """

    source_path = Path(path)
    explicit_schema_path = Path(schema_path)
    with explicit_schema_path.open("r", encoding="utf-8") as handle:
        schema = json.load(handle)
    if not isinstance(schema, Mapping):
        raise RuntimeError(f"JSON Schema must be a mapping: {explicit_schema_path}")

    expected_schema_version = _schema_const(schema, "schema") or SCHEMA_VERSION
    if raw.get("schema") != expected_schema_version:
        detected = raw.get("schema")
        raise RuntimeError(
            f"{kind} schema must be {expected_schema_version}: {source_path}. "
            f"Detected schema: {detected!r}. schema v1/v2 is no longer supported. "
            "Run: ros2 run robot_sim_bringup migrate_config --input "
            f"{source_path} --output <schema{expected_schema_version}.yaml>"
        )
    if raw.get("kind") != kind:
        raise RuntimeError(f"{kind} YAML must define kind: {kind}: {source_path}")

    try:
        from jsonschema import Draft202012Validator
    except ImportError:
        _fallback_validate(raw, schema, source_path, root_schema=schema)
        return

    validator = Draft202012Validator(schema)
    errors = sorted(validator.iter_errors(raw), key=lambda error: list(error.path))
    if errors:
        error = errors[0]
        location = _location(error.path)
        raise RuntimeError(
            f"{explicit_schema_path.name} validation failed at {location}: "
            f"{error.message}: {source_path}"
        )


def _schema_const(schema: Mapping[str, Any], field: str) -> Any:
    value = schema.get("properties", {}).get(field, {})
    return value.get("const") if isinstance(value, Mapping) else None


def _fallback_validate(
    value: Any,
    schema: Mapping[str, Any],
    path: Path,
    location: str = "<root>",
    *,
    root_schema: Mapping[str, Any],
) -> None:
    schema = _resolve_ref(schema, root_schema, path, location)

    if "oneOf" in schema:
        options = schema["oneOf"]
        matches = sum(
            _fallback_matches(value, option, path, location, root_schema)
            for option in options
        )
        if matches != 1:
            _invalid(path, location, "value does not match exactly one allowed shape")

    expected_type = schema.get("type")
    if expected_type and not _type_matches(value, expected_type):
        _invalid(path, location, f"expected {expected_type}")
    if "const" in schema and value != schema["const"]:
        _invalid(path, location, f"expected {schema['const']!r}")
    if "enum" in schema and value not in schema["enum"]:
        _invalid(path, location, f"expected one of {schema['enum']}")

    if isinstance(value, Mapping):
        required = schema.get("required", [])
        for key in required:
            if key not in value:
                _invalid(path, location, f"missing required key '{key}'")
        properties = schema.get("properties", {})
        for key, child in value.items():
            child_location = _child_location(location, str(key))
            if key in properties:
                _fallback_validate(
                    child,
                    properties[key],
                    path,
                    child_location,
                    root_schema=root_schema,
                )
                continue
            additional = schema.get("additionalProperties", True)
            if additional is False:
                _invalid(path, child_location, "additional property is not allowed")
            if isinstance(additional, Mapping):
                _fallback_validate(
                    child,
                    additional,
                    path,
                    child_location,
                    root_schema=root_schema,
                )

    if isinstance(value, list):
        if "minItems" in schema and len(value) < int(schema["minItems"]):
            _invalid(path, location, f"expected at least {schema['minItems']} items")
        if "maxItems" in schema and len(value) > int(schema["maxItems"]):
            _invalid(path, location, f"expected at most {schema['maxItems']} items")
        items = schema.get("items")
        if isinstance(items, Mapping):
            for index, child in enumerate(value):
                _fallback_validate(
                    child,
                    items,
                    path,
                    f"{location}[{index}]",
                    root_schema=root_schema,
                )

    if isinstance(value, str) and "pattern" in schema:
        if re.search(str(schema["pattern"]), value) is None:
            _invalid(path, location, f"value does not match pattern {schema['pattern']!r}")


def _fallback_matches(
    value: Any,
    schema: Mapping[str, Any],
    path: Path,
    location: str,
    root_schema: Mapping[str, Any],
) -> int:
    try:
        _fallback_validate(
            value,
            schema,
            path,
            location,
            root_schema=root_schema,
        )
    except RuntimeError:
        return 0
    return 1


def _resolve_ref(
    schema: Mapping[str, Any],
    root_schema: Mapping[str, Any],
    path: Path,
    location: str,
) -> Mapping[str, Any]:
    ref = schema.get("$ref")
    if not ref:
        return schema
    if not isinstance(ref, str) or not ref.startswith("#/"):
        _invalid(path, location, f"unsupported schema reference {ref!r}")
    resolved: Any = root_schema
    for part in ref[2:].split("/"):
        key = part.replace("~1", "/").replace("~0", "~")
        if not isinstance(resolved, Mapping) or key not in resolved:
            _invalid(path, location, f"unresolved schema reference {ref!r}")
        resolved = resolved[key]
    if not isinstance(resolved, Mapping):
        _invalid(path, location, f"schema reference {ref!r} is not a mapping")
    merged = dict(resolved)
    merged.update({key: value for key, value in schema.items() if key != "$ref"})
    return merged


def _type_matches(value: Any, expected_type: str | Sequence[str]) -> bool:
    if isinstance(expected_type, Sequence) and not isinstance(expected_type, str):
        return any(_type_matches(value, item) for item in expected_type)
    if expected_type == "object":
        return isinstance(value, Mapping)
    if expected_type == "array":
        return isinstance(value, list)
    if expected_type == "string":
        return isinstance(value, str)
    if expected_type == "number":
        return isinstance(value, (int, float)) and not isinstance(value, bool)
    if expected_type == "integer":
        return isinstance(value, int) and not isinstance(value, bool)
    if expected_type == "boolean":
        return isinstance(value, bool)
    if expected_type == "null":
        return value is None
    return True


def _location(parts: Sequence[Any]) -> str:
    location = ""
    for part in parts:
        location = (
            f"{location}[{part}]"
            if isinstance(part, int)
            else _child_location(location or "<root>", str(part))
        )
    return location or "<root>"


def _child_location(parent: str, child: str) -> str:
    return child if parent == "<root>" else f"{parent}.{child}"


def _invalid(path: Path, location: str, message: str) -> None:
    raise RuntimeError(f"schema validation failed at {location}: {message}: {path}")

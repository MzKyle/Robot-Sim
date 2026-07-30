import builtins
import json

import pytest

from robot_sim_config.schema_validation import validate_config_schema


def _schema(tmp_path):
    path = tmp_path / "thing.schema.json"
    path.write_text(
        json.dumps(
            {
                "$schema": "https://json-schema.org/draft/2020-12/schema",
                "type": "object",
                "required": ["schema", "kind", "payload"],
                "additionalProperties": False,
                "properties": {
                    "schema": {"const": 3},
                    "kind": {"const": "thing"},
                    "payload": {"$ref": "#/$defs/payload"},
                },
                "$defs": {
                    "payload": {
                        "oneOf": [
                            {"type": "string", "pattern": "^ok"},
                            {"type": "array", "minItems": 2, "items": {"type": "integer"}},
                        ]
                    }
                },
            }
        ),
        encoding="utf-8",
    )
    return path


@pytest.mark.parametrize("payload", ["okay", [1, 2]])
def test_canonical_validator_accepts_draft_2020_shapes(tmp_path, payload):
    validate_config_schema(
        {"schema": 3, "kind": "thing", "payload": payload},
        _schema(tmp_path),
        "thing",
        tmp_path / "thing.yaml",
    )


def test_fallback_matches_primary_validation(tmp_path, monkeypatch):
    real_import = builtins.__import__

    def without_jsonschema(name, *args, **kwargs):
        if name == "jsonschema":
            raise ImportError("forced fallback")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", without_jsonschema)
    with pytest.raises(RuntimeError, match="payload"):
        validate_config_schema(
            {"schema": 3, "kind": "thing", "payload": [1]},
            _schema(tmp_path),
            "thing",
            tmp_path / "thing.yaml",
        )


def test_version_failure_contains_migration_hint(tmp_path):
    with pytest.raises(RuntimeError, match="migrate_config"):
        validate_config_schema(
            {"schema": 2, "kind": "thing", "payload": "okay"},
            _schema(tmp_path),
            "thing",
            tmp_path / "thing.yaml",
        )

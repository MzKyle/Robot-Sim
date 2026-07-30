from pathlib import Path
from typing import Any, Mapping

from robot_sim_config.schema_validation import SCHEMA_VERSION
from robot_sim_config.schema_validation import validate_config_schema as _validate


def validate_config_schema(raw: Mapping[str, Any], schema_name: str, kind: str, path: Path | str) -> None:
    _validate(raw, _schema_dir() / schema_name, kind, path)


def _schema_dir() -> Path:
    for parent in Path(__file__).resolve().parents:
        candidate = parent / "schemas"
        if candidate.exists():
            return candidate
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("robot_sim_bringup")) / "schemas"

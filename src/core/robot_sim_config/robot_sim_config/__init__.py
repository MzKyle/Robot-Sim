"""Shared configuration primitives for robot_sim packages."""

from robot_sim_config.schema_validation import SCHEMA_VERSION, validate_config_schema

__all__ = ["SCHEMA_VERSION", "validate_config_schema"]

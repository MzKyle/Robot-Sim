"""Typed request model for the sim_smoke_helper CLI seam."""

from __future__ import annotations

from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Any, Mapping


@dataclass(frozen=True)
class SmokeCommandRequest:
    command: str
    profile: str = "panda"
    profile_file: str = ""
    mode: str = "full"
    sensor_overrides: str = ""
    timeout: float | None = None
    options: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_namespace(cls, args: Any) -> "SmokeCommandRequest":
        known = {
            "command",
            "profile",
            "profile_file",
            "mode",
            "sensor_overrides",
            "timeout",
            "handler",
        }
        return cls(
            command=str(args.command),
            profile=str(getattr(args, "profile", "panda")),
            profile_file=str(getattr(args, "profile_file", "")),
            mode=str(getattr(args, "mode", "full")),
            sensor_overrides=str(getattr(args, "sensor_overrides", "")),
            timeout=getattr(args, "timeout", None),
            options={
                key: value
                for key, value in vars(args).items()
                if key not in known
            },
        )

    def to_namespace(self) -> SimpleNamespace:
        return SimpleNamespace(
            command=self.command,
            profile=self.profile,
            profile_file=self.profile_file,
            mode=self.mode,
            sensor_overrides=self.sensor_overrides,
            timeout=self.timeout,
            **dict(self.options),
        )

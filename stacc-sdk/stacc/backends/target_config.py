"""External target configuration references. This module never opens devices."""
from __future__ import annotations

from dataclasses import dataclass
import re
from typing import Mapping

_REF = re.compile(r"config://[A-Za-z0-9_/-]+\Z")


@dataclass(frozen=True)
class ExternalTargetConfig:
    target: str
    controller_version: str
    firmware_version: str
    binding_refs: tuple[tuple[str, str], ...]

    @classmethod
    def from_dict(cls, data: Mapping):
        required = {"schema", "target", "controller_version", "firmware_version", "binding_refs"}
        if not isinstance(data, Mapping) or set(data) != required or data["schema"] != "rss-external-target/1.0":
            raise ValueError("invalid external target configuration")
        for key in ("target", "controller_version", "firmware_version"):
            if not isinstance(data[key], str) or not data[key].strip():
                raise ValueError(f"{key} is required")
        refs = data["binding_refs"]
        if not isinstance(refs, Mapping) or any(
            not isinstance(k, str) or not k or not isinstance(v, str) or not _REF.fullmatch(v)
            for k, v in refs.items()
        ):
            raise ValueError("binding_refs must map logical names to opaque config:// references")
        return cls(data["target"], data["controller_version"], data["firmware_version"],
                   tuple(sorted(refs.items())))

    def to_dict(self):
        return {"schema": "rss-external-target/1.0", "target": self.target,
                "controller_version": self.controller_version, "firmware_version": self.firmware_version,
                "binding_refs": dict(self.binding_refs)}

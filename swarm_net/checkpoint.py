from __future__ import annotations

from dataclasses import dataclass
import copy
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import Any


def normalize_json_keys(value: Any) -> Any:
    """Copy value with numeric keys renamed to their JSON object names."""
    if isinstance(value, list):
        return [normalize_json_keys(item) for item in value]
    if isinstance(value, tuple):
        return tuple(normalize_json_keys(item) for item in value)
    if not isinstance(value, dict):
        return value
    normalized: dict[Any, Any] = {}
    seen: set[str] = set()
    for key, item in value.items():
        name = _json_object_name(key)
        if name in seen:
            raise ValueError("ambiguous JSON key")
        seen.add(name)
        numeric = isinstance(key, float) or isinstance(key, int) and not isinstance(key, bool)
        normalized[name if numeric else key] = normalize_json_keys(item)
    return normalized


def _json_object_name(key: Any) -> str:
    if isinstance(key, str):
        return key
    if key is None or isinstance(key, (bool, int, float)):
        return json.dumps(key, allow_nan=False)
    raise TypeError(f"keys must be str, int, float, bool or None, not {type(key).__name__}")


@dataclass(frozen=True, slots=True)
class CheckpointData:
    """Immutable mission checkpoint payload."""

    step: int
    state: dict[str, Any]
    checksum: str


class MissionCheckpoint:
    """Atomic JSON mission checkpointing with backup crash recovery."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.backup_path = self.path.with_suffix(f"{self.path.suffix}.bak")

    @staticmethod
    def _compute_checksum(step: int, state: dict[str, Any]) -> str:
        ready = normalize_json_keys(state)
        raw = json.dumps(
            {"step": step, "state": ready},
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        )
        return hashlib.sha256(raw.encode("utf-8")).hexdigest()

    def save(self, state: dict[str, Any], step: int = 0) -> Path:
        """Persist state atomically via temp file, fsync, and os.replace."""
        self.path.parent.mkdir(parents=True, exist_ok=True)
        snapshot = normalize_json_keys(copy.deepcopy(state))
        payload = {
            "step": step,
            "state": snapshot,
            "checksum": self._compute_checksum(step, snapshot),
        }
        encoded = json.dumps(payload, sort_keys=True, allow_nan=False)
        tmp_path: Path | None = None
        try:
            with NamedTemporaryFile("w", dir=self.path.parent, delete=False, encoding="utf-8") as tmp:
                tmp_path = Path(tmp.name)
                tmp.write(encoded)
                tmp.flush()
                os.fsync(tmp.fileno())
            if self._read_valid(tmp_path) is None:
                raise OSError("unverified checkpoint")
            if self._read_valid(self.path) is not None:
                os.replace(self.path, self.backup_path)
            os.replace(tmp_path, self.path)
            tmp_path = None
        finally:
            if tmp_path is not None:
                tmp_path.unlink(missing_ok=True)
        return self.path

    def _read_valid(self, target: Path) -> CheckpointData | None:
        if not target.exists():
            return None
        try:
            data = json.loads(target.read_text(encoding="utf-8"))
            step = int(data["step"])
            state = dict(data["state"])
            checksum = str(data["checksum"])
            if checksum != self._compute_checksum(step, state):
                return None
        except (OSError, ValueError, TypeError, KeyError, OverflowError):
            return None
        return CheckpointData(step=step, state=state, checksum=checksum)

    def load(self) -> CheckpointData | None:
        """Load the latest valid checkpoint, falling back to backup on corruption."""
        return self._read_valid(self.path) or self._read_valid(self.backup_path)

    def clear(self) -> None:
        """Remove primary and backup checkpoint files."""
        self.path.unlink(missing_ok=True)
        self.backup_path.unlink(missing_ok=True)

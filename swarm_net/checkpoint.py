from __future__ import annotations

from dataclasses import asdict, dataclass
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import Any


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
        raw = json.dumps({"step": step, "state": state}, sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(raw.encode("utf-8")).hexdigest()

    def save(self, state: dict[str, Any], step: int = 0) -> Path:
        """Persist state atomically via temp file, fsync, and os.replace."""
        self.path.parent.mkdir(parents=True, exist_ok=True)
        payload = asdict(CheckpointData(step=step, state=state, checksum=self._compute_checksum(step, state)))
        if self.path.exists():
            os.replace(self.path, self.backup_path)
        with NamedTemporaryFile("w", dir=self.path.parent, delete=False, encoding="utf-8") as tmp:
            json.dump(payload, tmp, sort_keys=True)
            tmp.flush()
            os.fsync(tmp.fileno())
            tmp_path = Path(tmp.name)
        os.replace(tmp_path, self.path)
        return self.path

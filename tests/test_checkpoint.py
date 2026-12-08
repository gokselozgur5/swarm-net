from pathlib import Path
import hashlib
import json
import os
import threading

import pytest

from swarm_net.checkpoint import MissionCheckpoint


def _reject_non_finite(_token: str) -> None:
    raise ValueError("non-finite JSON number")


def test_checkpoint_save_and_load_roundtrip(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    ckpt.save({"drone_count": 4, "mode": "patrol"}, step=7)

    loaded = ckpt.load()
    assert loaded is not None
    assert loaded.step == 7
    assert loaded.state == {"drone_count": 4, "mode": "patrol"}


def test_checkpoint_crash_recovery_falls_back_to_backup(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    ckpt.save({"phase": "takeoff"}, step=1)
    ckpt.save({"phase": "cruise"}, step=2)

    ckpt.path.write_text("{corrupted-json", encoding="utf-8")
    recovered = ckpt.load()
    assert recovered is not None
    assert recovered.step == 1
    assert recovered.state == {"phase": "takeoff"}


def test_checkpoint_rejects_checksum_mismatch_and_clears(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    ckpt.save({"phase": "land"}, step=3)
    ckpt.path.write_text('{"step": 3, "state": {"phase": "hacked"}, "checksum": "bad"}', encoding="utf-8")

    assert ckpt.load() is None
    ckpt.clear()
    assert not ckpt.path.exists()
    assert not ckpt.backup_path.exists()


def test_save_copies_nested_value_once_and_preserves_wire_format(tmp_path: Path) -> None:
    copies = []

    class Label(str):
        def __deepcopy__(self, memo):
            copies.append(self)
            return Label(self)

    checkpoint = MissionCheckpoint(tmp_path / "record.json")
    checkpoint.save({"rows": [{"label": Label("alpha")}]}, step=4)
    assert copies == ["alpha"]
    expected = b'{"checksum": "c5565e63ca2b053e1ab6e64825aa623c4b95f08f0b54da2cc331e1210935705b", "state": {"rows": [{"label": "alpha"}]}, "step": 4}'
    assert checkpoint.path.read_bytes() == expected
    assert checkpoint.load().state == {"rows": [{"label": "alpha"}]}


def test_save_keeps_nested_snapshot_if_caller_mutates_during_checksum(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    state = {"display": {"label": "alpha"}}
    entered = threading.Event()
    release = threading.Event()
    original = MissionCheckpoint._compute_checksum

    def paused(step: int, value: dict) -> str:
        digest = original(step, value)
        entered.set()
        release.wait(timeout=5)
        return digest

    MissionCheckpoint._compute_checksum = staticmethod(paused)
    errors: list[BaseException] = []

    def writer() -> None:
        try:
            ckpt.save(state, step=4)
        except BaseException as exc:
            errors.append(exc)

    worker = threading.Thread(target=writer)
    try:
        worker.start()
        assert entered.wait(timeout=5)
        state["display"]["label"] = "beta"
    finally:
        release.set()
        worker.join(timeout=5)
        MissionCheckpoint._compute_checksum = staticmethod(original)

    assert errors == []
    loaded = ckpt.load()
    assert loaded is not None
    assert loaded.step == 4
    assert loaded.state == {"display": {"label": "alpha"}}


def test_snapshot_failure_leaves_prior_checkpoint(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    ckpt.save({"phase": "hold"}, step=1)

    class Frozen(dict):
        def __deepcopy__(self, memo: dict) -> dict:
            raise RuntimeError("snapshot failed")

    try:
        ckpt.save(Frozen({"phase": "next"}), step=2)
    except RuntimeError as exc:
        assert str(exc) == "snapshot failed"
    else:
        raise AssertionError("expected snapshot failure")

    loaded = ckpt.load()
    assert loaded is not None
    assert loaded.step == 1
    assert loaded.state == {"phase": "hold"}


def _temps(directory: Path) -> list[Path]:
    return [item for item in directory.iterdir() if item.name.startswith("tmp")]


def test_prepare_failure_keeps_backup_when_primary_is_damaged(tmp_path: Path) -> None:
    path = tmp_path / "mission.json"
    ckpt = MissionCheckpoint(path)
    ckpt.save({"phase": "takeoff"}, step=1)
    ckpt.save({"phase": "cruise"}, step=2)
    path.write_text("{corrupted-json", encoding="utf-8")
    original = os.fsync

    def fail_prepare(_fd: int) -> None:
        raise OSError("prepare failed")

    os.fsync = fail_prepare
    try:
        try:
            ckpt.save({"phase": "next"}, step=3)
        except OSError as exc:
            assert str(exc) == "prepare failed"
        else:
            raise AssertionError("expected prepare failure")
    finally:
        os.fsync = original

    loaded = MissionCheckpoint(path).load()
    assert loaded is not None
    assert loaded.step == 1
    assert loaded.state == {"phase": "takeoff"}
    assert _temps(tmp_path) == []

    restored = MissionCheckpoint(path)
    restored.save({"phase": "next"}, step=3)
    current = restored.load()
    assert current is not None
    assert current.step == 3
    path.write_text("{corrupted-json", encoding="utf-8")
    backup = MissionCheckpoint(path).load()
    assert backup is not None
    assert backup.step == 1
    assert backup.state == {"phase": "takeoff"}


def test_publish_failure_keeps_committed_checkpoint(tmp_path: Path) -> None:
    path = tmp_path / "mission.json"
    ckpt = MissionCheckpoint(path)
    ckpt.save({"phase": "hold"}, step=1)
    original = os.replace

    def fail_publish(src: str | Path, dst: str | Path) -> None:
        if Path(dst) == path:
            raise OSError("publish failed")
        original(src, dst)

    os.replace = fail_publish
    try:
        try:
            ckpt.save({"phase": "next"}, step=2)
        except OSError as exc:
            assert str(exc) == "publish failed"
        else:
            raise AssertionError("expected publish failure")
    finally:
        os.replace = original

    loaded = MissionCheckpoint(path).load()
    assert loaded is not None
    assert loaded.step == 1
    assert loaded.state == {"phase": "hold"}
    assert _temps(tmp_path) == []


def test_nested_numeric_keys_reload(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    ckpt.save({"counts": {2: "two", 10: "ten"}}, step=5)
    loaded = ckpt.load()
    assert loaded is not None
    assert loaded.state == {"counts": {"2": "two", "10": "ten"}}


def test_ambiguous_numeric_keys_do_not_replace_checkpoint(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    ckpt.save({"phase": "hold"}, step=1)
    previous = ckpt.path.read_bytes()
    try:
        ckpt.save({"counts": {2: "two", "2": "text"}}, step=2)
    except ValueError:
        pass
    else:
        raise AssertionError("expected ambiguous keys")
    assert ckpt.path.read_bytes() == previous
    loaded = ckpt.load()
    assert loaded is not None
    assert loaded.step == 1
    assert loaded.state == {"phase": "hold"}


def test_out_of_range_step_falls_back_to_backup(tmp_path: Path) -> None:
    path = tmp_path / "mission.json"
    ckpt = MissionCheckpoint(path)
    ckpt.save({"phase": "takeoff"}, step=1)
    ckpt.save({"phase": "cruise"}, step=2)
    path.write_text(
        path.read_text(encoding="utf-8").replace('"step": 2', '"step": 1e309', 1),
        encoding="utf-8",
    )

    recovered = MissionCheckpoint(path).load()
    assert recovered is not None
    assert recovered.step == 1
    assert recovered.state == {"phase": "takeoff"}

    ordinary = MissionCheckpoint(tmp_path / "ordinary.json")
    ordinary.save({"phase": "hold"}, step=4)
    loaded = ordinary.load()
    assert loaded is not None
    assert loaded.step == 4
    assert loaded.state == {"phase": "hold"}


def test_non_finite_state_does_not_replace_checkpoint(tmp_path: Path) -> None:
    ckpt = MissionCheckpoint(tmp_path / "mission.json")
    ckpt.save({"display": {"reading": 0.0, "note": None}}, step=1)
    previous = ckpt.path.read_bytes()
    assert not ckpt.backup_path.exists()
    for reading in (float("nan"), float("inf"), float("-inf")):
        try:
            ckpt.save({"display": {"reading": reading, "note": None}}, step=2)
        except ValueError:
            pass
        else:
            raise AssertionError("expected non-finite rejection")
        assert ckpt.path.read_bytes() == previous
        assert not ckpt.backup_path.exists()
    finite = {"display": {"reading": 1.25, "note": None}}
    ckpt.save(finite, step=3)
    loaded = ckpt.load()
    assert loaded is not None
    assert loaded.step == 3
    assert loaded.state == finite
    parsed = json.loads(ckpt.path.read_text(encoding="utf-8"), parse_constant=_reject_non_finite)
    assert parsed["state"] == finite


def test_out_of_range_step_without_backup_returns_none(tmp_path: Path) -> None:
    path = tmp_path / "mission.json"
    path.write_text('{"checksum": "x", "state": {}, "step": 1e309}', encoding="utf-8")
    assert MissionCheckpoint(path).load() is None


@pytest.mark.parametrize("reading", [float("nan"), float("inf")])
def test_legacy_nonfinite_checkpoint_recovery(tmp_path: Path, reading: float) -> None:
    checkpoint = MissionCheckpoint(tmp_path / "sample.json")
    payload = {"step": 2, "state": {"reading": reading}}
    raw = json.dumps(payload, sort_keys=True, separators=(",", ":"))
    checksum = hashlib.sha256(raw.encode()).hexdigest()
    checkpoint.path.write_text(json.dumps({**payload, "checksum": checksum}))

    assert checkpoint.load() is None
    MissionCheckpoint(checkpoint.backup_path).save({"reading": 10}, step=1)
    original_backup = checkpoint.backup_path.read_bytes()
    assert checkpoint.load().step == 1
    checkpoint.save({"reading": 30}, step=3)
    assert checkpoint.load().step == 3
    assert checkpoint.backup_path.read_bytes() == original_backup
    assert set(tmp_path.iterdir()) == {checkpoint.path, checkpoint.backup_path}

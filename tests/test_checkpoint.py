from pathlib import Path
import threading

from swarm_net.checkpoint import MissionCheckpoint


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

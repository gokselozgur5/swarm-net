from pathlib import Path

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

"""Unit tests for patrol_aim_heading."""

import math
import pytest

from swarm_net.patrol_aim_heading import AimHeadingInput, AimPose, patrol_aim_heading


def _aim(x: float, y: float, tx: float, ty: float, hold: float) -> AimHeadingInput:
    return AimHeadingInput(
        pose=AimPose(x_m=x, y_m=y),
        target=AimPose(x_m=tx, y_m=ty),
        hold_rad=hold,
    )


def test_bearing_is_from_the_current_pose() -> None:
    east = patrol_aim_heading(_aim(2.0, -3.0, 5.0, -3.0, 1.0))
    assert east == pytest.approx(0.0, abs=1e-12)
    north = patrol_aim_heading(_aim(2.0, -3.0, 2.0, 1.0, 1.0))
    assert north == pytest.approx(math.pi / 2.0, abs=1e-12)


def test_coincident_pose_keeps_the_hold() -> None:
    held = patrol_aim_heading(_aim(4.0, 5.0, 4.0, 5.0, -0.3))
    assert held == pytest.approx(-0.3, abs=1e-12)


def test_rejects_non_finite_pose() -> None:
    with pytest.raises(ValueError, match="pose must be finite"):
        patrol_aim_heading(_aim(math.nan, 0.0, 1.0, 0.0, 0.0))

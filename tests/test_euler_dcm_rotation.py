"""Unit tests for ZYX aerospace Euler-to-DCM rotation."""

import math
import pytest

from swarm_net.euler_dcm_rotation import Dcm3x3, EulerAngles


def test_roundtrip_body_to_ned_and_back() -> None:
    angles = EulerAngles(0.2, -0.3, 0.7)
    dcm = Dcm3x3.from_euler(angles)
    vec = (1.5, -2.0, 0.5)
    ned = dcm.body_to_ned(vec)
    back = dcm.ned_to_body(ned)
    assert back == pytest.approx(vec, abs=1e-12)


def test_yaw_90_rotates_body_x_to_ned_east() -> None:
    dcm = Dcm3x3.from_euler(EulerAngles(0.0, 0.0, math.pi / 2))
    ned = dcm.body_to_ned((1.0, 0.0, 0.0))
    assert ned == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)


def test_inverse_euler_and_gimbal_lock() -> None:
    angles = EulerAngles(0.25, -0.4, 1.1)
    recovered = Dcm3x3.from_euler(angles).to_euler()
    assert recovered.roll_rad == pytest.approx(angles.roll_rad, abs=1e-12)
    assert recovered.pitch_rad == pytest.approx(angles.pitch_rad, abs=1e-12)
    assert recovered.yaw_rad == pytest.approx(angles.yaw_rad, abs=1e-12)

    gimbal = Dcm3x3.from_euler(EulerAngles(0.3, math.pi / 2, 0.8)).to_euler()
    assert gimbal.pitch_rad == pytest.approx(math.pi / 2, abs=1e-7)
    assert gimbal.roll_rad == 0.0


def test_reject_pitch_sine_inside_gimbal_band() -> None:
    roll_in, yaw_in = 0.3, 0.8
    near_ok = 1.5703491131956633
    e_near = Dcm3x3.from_euler(EulerAngles(roll_in, near_ok, yaw_in)).to_euler()
    assert e_near.roll_rad == 0.3
    assert e_near.pitch_rad == 1.5703491131955394
    assert e_near.yaw_rad == 0.8

    e_mid = Dcm3x3.from_euler(EulerAngles(roll_in, 0.4, yaw_in)).to_euler()
    assert e_mid.roll_rad == 0.3
    assert e_mid.pitch_rad == 0.4
    assert e_mid.yaw_rad in (0.8, 0.7999999999999999)

    too_close = 1.5703491131956635
    with pytest.raises(ValueError, match="pitch sine gap must reach 1e-7"):
        Dcm3x3.from_euler(EulerAngles(roll_in, too_close, yaw_in)).to_euler()

    e_lock = Dcm3x3.from_euler(EulerAngles(roll_in, math.pi / 2, yaw_in)).to_euler()
    assert e_lock.roll_rad == 0.0
    assert e_lock.pitch_rad == 1.5707963267948966
    assert e_lock.yaw_rad == 0.5000000000000001


def test_rejects_non_finite_inputs() -> None:
    with pytest.raises(ValueError):
        EulerAngles(math.nan, 0.0, 0.0)
    dcm = Dcm3x3.from_euler(EulerAngles(0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        dcm.body_to_ned((math.inf, 0.0, 0.0))


def test_body_to_ned_rejects_non_finite_dcm() -> None:
    identity = Dcm3x3.from_euler(EulerAngles(0.0, 0.0, 0.0))
    assert identity.body_to_ned((1.0, 0.0, 0.0)) == (1.0, 0.0, 0.0)
    bad = Dcm3x3(data=((float("nan"), 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)))
    with pytest.raises(ValueError):
        bad.body_to_ned((1.0, 0.0, 0.0))


def test_ned_to_body_rejects_non_finite_dcm() -> None:
    identity = Dcm3x3.from_euler(EulerAngles(0.0, 0.0, 0.0))
    assert identity.ned_to_body((1.0, 0.0, 0.0)) == (1.0, 0.0, 0.0)
    bad = Dcm3x3(data=((float("nan"), 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)))
    with pytest.raises(ValueError):
        bad.ned_to_body((1.0, 0.0, 0.0))

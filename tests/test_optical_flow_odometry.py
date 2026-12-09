"""Unit tests for gyro-compensated optical flow odometry."""

import math
import pytest

from swarm_net.optical_flow_odometry import OpticalFlowOdometry, OpticalFlowSample, OpticalFlowState


def test_gyro_compensation_and_integration() -> None:
    odom = OpticalFlowOdometry()
    st = odom.update(OpticalFlowSample(0.5, -0.2, 0.1, 0.05, 10.0, 0.5))
    assert math.isclose(st.vx_m_s, 4.0)
    assert math.isclose(st.vy_m_s, -2.5)
    assert math.isclose(st.pos_x_m, 2.0)
    assert math.isclose(st.pos_y_m, -1.25)
    odom.reset()
    assert odom.state == OpticalFlowState()


@pytest.mark.parametrize(
    "sample",
    [
        OpticalFlowSample(0.1, 0.1, 0.0, 0.0, 0.0, 0.1),
        OpticalFlowSample(0.1, 0.1, 0.0, 0.0, -1.0, 0.1),
        OpticalFlowSample(0.1, 0.1, 0.0, 0.0, 5.0, 0.0),
        OpticalFlowSample(math.nan, 0.1, 0.0, 0.0, 5.0, 0.1),
        OpticalFlowSample(0.1, math.inf, 0.0, 0.0, 5.0, 0.1),
    ],
)
def test_validation_guards(sample: OpticalFlowSample) -> None:
    odom = OpticalFlowOdometry()
    with pytest.raises(ValueError):
        odom.update(sample)

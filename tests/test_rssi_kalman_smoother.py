import math
import pytest

from swarm_net.rssi_kalman_smoother import RssiKalmanConfig, RssiKalmanSmoother


def _default_config() -> RssiKalmanConfig:
    return RssiKalmanConfig(
        process_noise=0.5,
        measurement_noise=4.0,
        initial_estimate_dbm=-70.0,
        initial_variance=2.0,
        fade_margin_threshold_dbm=-80.0,
    )


def test_rejects_invalid_configs_and_inputs() -> None:
    bad_neg = RssiKalmanConfig(
        process_noise=-0.1,
        measurement_noise=4.0,
        initial_estimate_dbm=-70.0,
        initial_variance=2.0,
        fade_margin_threshold_dbm=-80.0,
    )
    with pytest.raises(ValueError):
        RssiKalmanSmoother(bad_neg)

    bad_nan = RssiKalmanConfig(
        process_noise=math.nan,
        measurement_noise=4.0,
        initial_estimate_dbm=-70.0,
        initial_variance=2.0,
        fade_margin_threshold_dbm=-80.0,
    )
    with pytest.raises(ValueError):
        RssiKalmanSmoother(bad_nan)

    smoother = RssiKalmanSmoother(_default_config())
    with pytest.raises(ValueError):
        smoother.update(math.inf)


def test_smooths_noisy_rssi_and_triggers_fade_alert() -> None:
    smoother = RssiKalmanSmoother(_default_config())
    for _ in range(10):
        est = smoother.update(-85.0)
        assert est.rssi_dbm <= -70.0
    final_est = smoother.current()
    assert final_est.fade_alert is True
    assert final_est.rssi_dbm < -80.0
    assert final_est.variance < 2.0

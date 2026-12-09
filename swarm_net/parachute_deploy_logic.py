from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ChuteDeployConfig:
    freefall_accel_max_mps2: float
    tumble_angle_rad: float
    min_agl_m: float
    arm_hysteresis_m: float
    trigger_samples: int


@dataclass
class ChuteDeployState:
    armed: bool = False
    deployed: bool = False
    fault_samples: int = 0


def validate_config(cfg: ChuteDeployConfig) -> None:
    if not math.isfinite(cfg.freefall_accel_max_mps2) or cfg.freefall_accel_max_mps2 < 0.0:
        raise ValueError("freefall_accel_max_mps2")
    if not math.isfinite(cfg.tumble_angle_rad) or cfg.tumble_angle_rad <= 0.0 or cfg.tumble_angle_rad > math.pi:
        raise ValueError("tumble_angle_rad")
    if not math.isfinite(cfg.min_agl_m) or cfg.min_agl_m < 0.0:
        raise ValueError("min_agl_m")
    if not math.isfinite(cfg.arm_hysteresis_m) or cfg.arm_hysteresis_m < 0.0:
        raise ValueError("arm_hysteresis_m")
    if cfg.trigger_samples <= 0:
        raise ValueError("trigger_samples")


def step_parachute_deploy(
    state: ChuteDeployState, cfg: ChuteDeployConfig, accel_mag_mps2: float, tilt_rad: float, agl_m: float
) -> bool:
    validate_config(cfg)
    if not math.isfinite(accel_mag_mps2) or accel_mag_mps2 < 0.0:
        raise ValueError("accel_mag_mps2")
    if not math.isfinite(tilt_rad) or tilt_rad < 0.0:
        raise ValueError("tilt_rad")
    if not math.isfinite(agl_m):
        raise ValueError("agl_m")
    if state.deployed:
        return True
    if not state.armed and agl_m >= cfg.min_agl_m + cfg.arm_hysteresis_m:
        state.armed = True
    elif state.armed and agl_m < cfg.min_agl_m:
        state.armed = False
        state.fault_samples = 0
        return False
    if state.armed:
        if accel_mag_mps2 <= cfg.freefall_accel_max_mps2 or tilt_rad >= cfg.tumble_angle_rad:
            state.fault_samples += 1
            if state.fault_samples >= cfg.trigger_samples:
                state.deployed = True
        else:
            state.fault_samples = 0
    return state.deployed

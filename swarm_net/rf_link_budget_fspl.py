from dataclasses import dataclass
import math

SPEED_OF_LIGHT_MPS = 299_792_458.0


@dataclass(frozen=True)
class LinkBudgetConfig:
    tx_power_dbm: float
    tx_gain_dbi: float
    rx_gain_dbi: float
    cable_loss_db: float
    rx_sensitivity_dbm: float
    freq_hz: float
    distance_m: float


@dataclass(frozen=True)
class LinkBudgetResult:
    fspl_db: float
    rx_power_dbm: float
    fade_margin_db: float
    max_range_m: float


def validate_link_config(cfg: LinkBudgetConfig) -> None:
    vals = (
        cfg.tx_power_dbm, cfg.tx_gain_dbi, cfg.rx_gain_dbi,
        cfg.cable_loss_db, cfg.rx_sensitivity_dbm, cfg.freq_hz, cfg.distance_m,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("all link budget inputs must be finite")
    if cfg.freq_hz <= 0.0:
        raise ValueError("frequency must be positive")
    if cfg.distance_m <= 0.0:
        raise ValueError("distance must be positive")
    if cfg.cable_loss_db < 0.0:
        raise ValueError("cable loss must be non-negative")


def compute_fspl_db(distance_m: float, freq_hz: float) -> float:
    if not (math.isfinite(distance_m) and math.isfinite(freq_hz)):
        raise ValueError("distance and frequency must be finite")
    if freq_hz <= 0.0:
        raise ValueError("frequency must be positive")
    if distance_m <= 0.0:
        raise ValueError("distance must be positive")
    return 20.0 * math.log10(4.0 * math.pi * distance_m * freq_hz / SPEED_OF_LIGHT_MPS)


def compute_link_budget(cfg: LinkBudgetConfig) -> LinkBudgetResult:
    validate_link_config(cfg)
    fspl_db = compute_fspl_db(cfg.distance_m, cfg.freq_hz)
    eirp_plus_rx = cfg.tx_power_dbm + cfg.tx_gain_dbi + cfg.rx_gain_dbi - cfg.cable_loss_db
    rx_power_dbm = eirp_plus_rx - fspl_db
    fade_margin_db = rx_power_dbm - cfg.rx_sensitivity_dbm
    max_fspl_db = eirp_plus_rx - cfg.rx_sensitivity_dbm
    max_range_m = (SPEED_OF_LIGHT_MPS / (4.0 * math.pi * cfg.freq_hz)) * (10.0 ** (max_fspl_db / 20.0))
    return LinkBudgetResult(
        fspl_db=fspl_db,
        rx_power_dbm=rx_power_dbm,
        fade_margin_db=fade_margin_db,
        max_range_m=max_range_m,
    )

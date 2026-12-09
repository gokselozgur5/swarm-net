from dataclasses import dataclass
import math


@dataclass(frozen=True)
class RssiLogDistConfig:
    tx_power_1m_dbm: float
    path_loss_exp: float


@dataclass(frozen=True)
class RssiAnchor2D:
    x_m: float
    y_m: float
    rssi_dbm: float


def validate_config(cfg: RssiLogDistConfig) -> None:
    if not (math.isfinite(cfg.tx_power_1m_dbm) and math.isfinite(cfg.path_loss_exp)):
        raise ValueError("Non-finite config parameter")
    if cfg.path_loss_exp <= 0.0:
        raise ValueError("Path loss exponent must be positive")


def rssi_to_range_m(rssi_dbm: float, cfg: RssiLogDistConfig) -> float:
    validate_config(cfg)
    if not math.isfinite(rssi_dbm):
        raise ValueError("Non-finite RSSI value")
    return 10.0 ** ((cfg.tx_power_1m_dbm - rssi_dbm) / (10.0 * cfg.path_loss_exp))


def trilaterate_2d_rssi(anchors: list[RssiAnchor2D], cfg: RssiLogDistConfig) -> tuple[float, float]:
    validate_config(cfg)
    if len(anchors) < 3:
        raise ValueError("At least 3 anchors are required")
    for a in anchors:
        if not (math.isfinite(a.x_m) and math.isfinite(a.y_m) and math.isfinite(a.rssi_dbm)):
            raise ValueError("Non-finite anchor value")
    d0 = rssi_to_range_m(anchors[0].rssi_dbm, cfg)
    x0, y0 = anchors[0].x_m, anchors[0].y_m
    ata00 = ata01 = ata11 = atb0 = atb1 = 0.0
    for a in anchors[1:]:
        di = rssi_to_range_m(a.rssi_dbm, cfg)
        ax, ay = a.x_m - x0, a.y_m - y0
        b = 0.5 * (a.x_m * a.x_m - x0 * x0 + a.y_m * a.y_m - y0 * y0 - di * di + d0 * d0)
        ata00 += ax * ax
        ata01 += ax * ay
        ata11 += ay * ay
        atb0 += ax * b
        atb1 += ay * b
    det = ata00 * ata11 - ata01 * ata01
    if abs(det) < 1e-12:
        raise ValueError("Singular anchor geometry")
    return ((ata11 * atb0 - ata01 * atb1) / det, (ata00 * atb1 - ata01 * atb0) / det)

"""CRSF/ELRS 10-byte link-statistics parser and RF link quality scorer."""

from dataclasses import dataclass
import math
import struct


@dataclass(frozen=True)
class CrsfLinkConfig:
    failsafe_rssi_dbm: int = -105
    failsafe_lq: int = 50
    failsafe_snr_db: int = -10


@dataclass(frozen=True)
class CrsfLinkStats:
    uplink_rssi_1_dbm: int
    uplink_rssi_2_dbm: int
    uplink_lq: int
    uplink_snr_db: int
    active_antenna: int
    rf_mode: int
    tx_power: int
    downlink_rssi_dbm: int
    downlink_lq: int
    downlink_snr_db: int

    @classmethod
    def unpack(cls, payload: bytes) -> "CrsfLinkStats":
        if len(payload) != 10:
            raise ValueError(f"Expected 10-byte CRSF payload, got {len(payload)}")
        r1, r2, ulq, usnr, ant, mode, pwr, dr, dlq, dsnr = struct.unpack("<BBBbBBBBBb", payload)
        if not 0 <= ulq <= 100 or not 0 <= dlq <= 100:
            raise ValueError("Link quality must be in 0..=100")
        if ant not in (0, 1):
            raise ValueError(f"Active antenna must be 0 or 1, got {ant}")
        return cls(-r1, -r2, ulq, usnr, ant, mode, pwr, -dr, dlq, dsnr)

    def pack(self) -> bytes:
        if not 0 <= self.uplink_lq <= 100 or not 0 <= self.downlink_lq <= 100:
            raise ValueError("Link quality must be in 0..=100")
        if self.active_antenna not in (0, 1):
            raise ValueError(f"Active antenna must be 0 or 1, got {self.active_antenna}")
        clamp = lambda v: max(0, min(255, -v))
        return struct.pack(
            "<BBBbBBBBBb",
            clamp(self.uplink_rssi_1_dbm), clamp(self.uplink_rssi_2_dbm),
            self.uplink_lq, self.uplink_snr_db, self.active_antenna,
            self.rf_mode, self.tx_power, clamp(self.downlink_rssi_dbm),
            self.downlink_lq, self.downlink_snr_db,
        )

    def best_uplink_rssi_dbm(self) -> int:
        if not math.isfinite(self.uplink_rssi_1_dbm) or not math.isfinite(self.uplink_rssi_2_dbm):
            raise ValueError("uplink RSSI must be finite")
        return max(self.uplink_rssi_1_dbm, self.uplink_rssi_2_dbm)

    def failsafe_margin_db(self, cfg: CrsfLinkConfig) -> int:
        return self.best_uplink_rssi_dbm() - cfg.failsafe_rssi_dbm

    def is_failsafe_risk(self, cfg: CrsfLinkConfig) -> bool:
        if not math.isfinite(self.uplink_snr_db):
            raise ValueError("uplink_snr_db must be finite")
        if not math.isfinite(self.uplink_lq):
            raise ValueError("uplink_lq must be finite")
        if (
            not math.isfinite(cfg.failsafe_rssi_dbm)
            or not math.isfinite(cfg.failsafe_lq)
            or not math.isfinite(cfg.failsafe_snr_db)
        ):
            raise ValueError("failsafe threshold must be finite")
        return (
            self.best_uplink_rssi_dbm() <= cfg.failsafe_rssi_dbm
            or self.uplink_lq < cfg.failsafe_lq
            or self.uplink_snr_db < cfg.failsafe_snr_db
        )

    def link_quality_score(self, cfg: CrsfLinkConfig) -> float:
        if not math.isfinite(self.uplink_snr_db):
            raise ValueError("uplink_snr_db must be finite")
        if not math.isfinite(self.uplink_lq):
            raise ValueError("uplink_lq must be finite")
        if not math.isfinite(cfg.failsafe_snr_db):
            raise ValueError("failsafe_snr_db must be finite")
        if not math.isfinite(cfg.failsafe_rssi_dbm):
            raise ValueError("failsafe_rssi_dbm must be finite")
        lq_norm = self.uplink_lq / 100.0
        rssi_span = max(1.0, float(-50 - cfg.failsafe_rssi_dbm))
        rssi_norm = max(0.0, min(1.0, (self.best_uplink_rssi_dbm() - cfg.failsafe_rssi_dbm) / rssi_span))
        snr_span = max(1.0, float(10 - cfg.failsafe_snr_db))
        snr_norm = max(0.0, min(1.0, (self.uplink_snr_db - cfg.failsafe_snr_db) / snr_span))
        return 0.5 * lq_norm + 0.3 * rssi_norm + 0.2 * snr_norm

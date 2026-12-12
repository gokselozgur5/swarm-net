"""Solar fixed-wing MPPT tracker and net energy balance estimator."""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import Enum
import math


class EnduranceMode(str, Enum):
    """Operational net energy regime for solar-assisted flight."""

    NET_SURPLUS = "net_surplus"
    SUSTAINING = "sustaining"
    NET_DEFICIT = "net_deficit"
    NIGHT_DRAIN = "night_drain"


@dataclass(frozen=True)
class SolarPanelConfig:
    """Photovoltaic wing surface and thermal derating parameters."""

    wing_area_m2: float = 1.2
    panel_fill_factor: float = 0.85
    cell_efficiency: float = 0.22
    mppt_efficiency: float = 0.96
    temp_coeff_per_c: float = -0.004
    stc_temp_c: float = 25.0
    noct_temp_c: float = 45.0
    albedo_factor: float = 0.15


@dataclass(frozen=True)
class MPPTConfig:
    """Perturb-and-Observe MPPT controller tuning parameters."""

    v_oc_nominal: float = 21.6
    v_mp_init: float = 17.5
    v_min: float = 10.0
    v_max: float = 24.0
    step_v: float = 0.25
    hysteresis_w: float = 0.1
    min_power_w: float = 0.5


@dataclass(frozen=True)
class WingAttitude:
    """Fixed-wing body Euler angles in degrees (Z-down NED convention)."""

    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    heading_deg: float = 0.0


@dataclass(frozen=True)
class SolarIrradiance:
    """Atmospheric solar irradiance and ambient thermal state."""

    direct_normal_wm2: float
    diffuse_horizontal_wm2: float
    sun_azimuth_deg: float
    sun_elevation_deg: float
    ambient_temp_c: float = 20.0
    cloud_factor: float = 1.0


def validate_solar_panel_config(cfg: SolarPanelConfig) -> None:
    """Validate photovoltaic wing geometry, efficiency, and thermal coefficients."""
    nums = (
        cfg.wing_area_m2, cfg.panel_fill_factor, cfg.cell_efficiency,
        cfg.mppt_efficiency, cfg.temp_coeff_per_c, cfg.stc_temp_c,
        cfg.noct_temp_c, cfg.albedo_factor,
    )
    if not all(math.isfinite(v) for v in nums):
        raise ValueError("all SolarPanelConfig fields must be finite")
    if cfg.wing_area_m2 <= 0.0:
        raise ValueError("wing_area_m2 must be positive")
    if not (0.0 < cfg.panel_fill_factor <= 1.0 and 0.0 < cfg.cell_efficiency <= 1.0 and 0.0 < cfg.mppt_efficiency <= 1.0):
        raise ValueError("fill factor and efficiencies must be in (0, 1]")
    if cfg.temp_coeff_per_c > 0.0 or not (0.0 <= cfg.albedo_factor <= 1.0):
        raise ValueError("temp_coeff_per_c must be <= 0 and albedo_factor in [0, 1]")


def validate_mppt_config(cfg: MPPTConfig) -> None:
    """Validate MPPT voltage envelope, step size, and power hysteresis."""
    nums = (
        cfg.v_oc_nominal, cfg.v_mp_init, cfg.v_min, cfg.v_max,
        cfg.step_v, cfg.hysteresis_w, cfg.min_power_w,
    )
    if not all(math.isfinite(v) for v in nums):
        raise ValueError("all MPPTConfig fields must be finite")
    if not (0.0 < cfg.v_min <= cfg.v_mp_init <= cfg.v_max):
        raise ValueError("Require 0 < v_min <= v_mp_init <= v_max")
    if cfg.v_oc_nominal <= cfg.v_min or cfg.step_v <= 0.0:
        raise ValueError("v_oc_nominal must exceed v_min and step_v must be positive")
    if cfg.hysteresis_w < 0.0 or cfg.min_power_w < 0.0:
        raise ValueError("hysteresis_w and min_power_w must be non-negative")


def validate_solar_irradiance(irr: SolarIrradiance) -> None:
    """Validate solar irradiance inputs and sun elevation bounds."""
    nums = (
        irr.direct_normal_wm2, irr.diffuse_horizontal_wm2,
        irr.sun_azimuth_deg, irr.sun_elevation_deg,
        irr.ambient_temp_c, irr.cloud_factor,
    )
    if not all(math.isfinite(v) for v in nums):
        raise ValueError("all SolarIrradiance fields must be finite")
    if irr.direct_normal_wm2 < 0.0 or irr.diffuse_horizontal_wm2 < 0.0:
        raise ValueError("irradiance components must be non-negative")
    if not (-90.0 <= irr.sun_elevation_deg <= 90.0):
        raise ValueError("sun_elevation_deg must be in [-90, 90]")
    if not (0.0 <= irr.cloud_factor <= 1.0):
        raise ValueError("cloud_factor must be in [0, 1]")


def sun_unit_vector_ned(azimuth_deg: float, elevation_deg: float) -> tuple[float, float, float]:
    """Return NED unit vector pointing from observer toward the sun."""
    if not (math.isfinite(azimuth_deg) and math.isfinite(elevation_deg)):
        raise ValueError("sun azimuth and elevation must be finite")
    az, el = math.radians(azimuth_deg), math.radians(elevation_deg)
    cos_el = math.cos(el)
    return (cos_el * math.cos(az), cos_el * math.sin(az), -math.sin(el))


def wing_up_vector_ned(att: WingAttitude) -> tuple[float, float, float]:
    """Compute NED unit normal of upper wing surface from roll, pitch, and heading."""
    if not all(math.isfinite(v) for v in (att.roll_deg, att.pitch_deg, att.heading_deg)):
        raise ValueError("WingAttitude angles must be finite")
    phi = math.radians(att.roll_deg)
    theta = math.radians(att.pitch_deg)
    psi = math.radians(att.heading_deg)
    x2 = -math.cos(phi) * math.sin(theta)
    y2 = math.sin(phi)
    z2 = -math.cos(phi) * math.cos(theta)
    n = x2 * math.cos(psi) - y2 * math.sin(psi)
    e = x2 * math.sin(psi) + y2 * math.cos(psi)
    return (n, e, z2)


def solar_incidence_cos(att: WingAttitude, sun_azimuth_deg: float, sun_elevation_deg: float) -> float:
    """Compute clamped cosine of solar incidence angle on the upper wing surface."""
    if sun_elevation_deg <= 0.0:
        return 0.0
    wn, we, wd = wing_up_vector_ned(att)
    sn, se, sd = sun_unit_vector_ned(sun_azimuth_deg, sun_elevation_deg)
    return max(0.0, wn * sn + we * se + wd * sd)


def estimate_poa_irradiance_wm2(
    irr: SolarIrradiance, att: WingAttitude = WingAttitude(), albedo_factor: float = 0.15
) -> float:
    """Estimate plane-of-array irradiance (W/m^2) on the tilted upper wing surface."""
    if not math.isfinite(albedo_factor):
        raise ValueError("albedo_factor must be finite")
    validate_solar_irradiance(irr)
    if irr.sun_elevation_deg <= 0.0:
        return 0.0
    cos_inc = solar_incidence_cos(att, irr.sun_azimuth_deg, irr.sun_elevation_deg)
    up_z = -wing_up_vector_ned(att)[2]
    sky_view = 0.5 * (1.0 + up_z)
    ground_view = 0.5 * (1.0 - up_z)
    ghi = irr.direct_normal_wm2 * math.sin(math.radians(irr.sun_elevation_deg)) + irr.diffuse_horizontal_wm2
    poa = irr.cloud_factor * (
        irr.direct_normal_wm2 * cos_inc + irr.diffuse_horizontal_wm2 * sky_view + ghi * albedo_factor * ground_view
    )
    return max(0.0, poa)


def cell_temperature_c(ambient_temp_c: float, poa_wm2: float, noct_temp_c: float = 45.0) -> float:
    """Estimate photovoltaic cell temperature in Celsius using NOCT thermal model."""
    if not math.isfinite(ambient_temp_c):
        raise ValueError("ambient_temp_c must be finite")
    if not math.isfinite(poa_wm2):
        raise ValueError("poa_wm2 must be finite")
    if not math.isfinite(noct_temp_c):
        raise ValueError("noct_temp_c must be finite")
    return ambient_temp_c + (noct_temp_c - 20.0) * (max(0.0, poa_wm2) / 800.0)


def estimate_solar_power_w(
    irr: SolarIrradiance, att: WingAttitude = WingAttitude(), cfg: SolarPanelConfig = SolarPanelConfig()
) -> float:
    """Estimate electrical MPPT output power (W) after thermal derating."""
    validate_solar_panel_config(cfg)
    poa = estimate_poa_irradiance_wm2(irr, att, cfg.albedo_factor)
    t_cell = cell_temperature_c(irr.ambient_temp_c, poa, cfg.noct_temp_c)
    raw_derate = 1.0 + cfg.temp_coeff_per_c * (t_cell - cfg.stc_temp_c)
    if raw_derate < 0.1:
        raise ValueError("thermal derate must be at least 0.1")
    thermal_derate = max(0.1, raw_derate)
    return poa * cfg.wing_area_m2 * cfg.panel_fill_factor * cfg.cell_efficiency * cfg.mppt_efficiency * thermal_derate


def pv_power_at_voltage(v_pv: float, p_mpp: float, v_mp: float, v_oc: float) -> float:
    """Evaluate unimodal PV power-voltage curve peaking at (v_mp, p_mpp)."""
    if not math.isfinite(v_oc):
        raise ValueError("v_oc must be finite")
    if not math.isfinite(v_pv):
        raise ValueError("v_pv must be finite")
    if not math.isfinite(v_mp):
        raise ValueError("v_mp must be finite")
    if not math.isfinite(p_mpp):
        raise ValueError("p_mpp must be finite")
    if not (0.0 < v_mp < v_oc) or p_mpp <= 0.0 or v_pv <= 0.0 or v_pv >= v_oc:
        return 0.0
    if v_pv <= v_mp:
        return p_mpp * (v_pv / v_mp)
    return max(0.0, p_mpp * (1.0 - ((v_pv - v_mp) / (v_oc - v_mp)) ** 2))


@dataclass(frozen=True)
class MPPTCommand:
    """Output setpoint and diagnostics from one Perturb-and-Observe cycle."""

    target_voltage_v: float
    measured_power_w: float
    delta_v: float
    tracking_locked: bool
    active: bool


class PerturbObserveMPPT:
    """Stateful Perturb-and-Observe maximum power point voltage tracker."""

    def __init__(self, config: MPPTConfig | None = None) -> None:
        self.config = config or MPPTConfig()
        validate_mppt_config(self.config)
        self._target_v = self.config.v_mp_init
        self._prev_v: float | None = None
        self._prev_p: float | None = None
        self._direction = 1.0

    def _advance_voltage(self, base_v: float) -> float:
        next_v = min(self.config.v_max, max(self.config.v_min, base_v + self._direction * self.config.step_v))
        if next_v == base_v:
            self._direction = -self._direction
        self._target_v = next_v
        return next_v

    def step(self, measured_voltage_v: float, measured_current_a: float) -> MPPTCommand:
        """Advance MPPT tracker by one voltage and current measurement sample."""
        if not (math.isfinite(measured_voltage_v) and math.isfinite(measured_current_a)):
            raise ValueError("measured voltage and current must be finite")
        if measured_voltage_v < 0.0 or measured_current_a < 0.0:
            raise ValueError("measured voltage and current must be non-negative")
        power_w = measured_voltage_v * measured_current_a
        if power_w < self.config.min_power_w:
            self._prev_v, self._prev_p = None, None
            return MPPTCommand(self._target_v, power_w, 0.0, False, False)
        if self._prev_v is None or self._prev_p is None:
            self._prev_v, self._prev_p = measured_voltage_v, power_w
            next_v = self._advance_voltage(measured_voltage_v)
            return MPPTCommand(next_v, power_w, next_v - measured_voltage_v, False, True)
        dp, dv = power_w - self._prev_p, measured_voltage_v - self._prev_v
        locked = abs(dp) <= self.config.hysteresis_w
        if not locked and dv != 0.0:
            self._direction = 1.0 if dp * dv > 0.0 else -1.0
        next_v = self._target_v if locked else self._advance_voltage(measured_voltage_v)
        self._prev_v, self._prev_p = measured_voltage_v, power_w
        return MPPTCommand(next_v, power_w, 0.0 if locked else next_v - measured_voltage_v, locked, True)


@dataclass(frozen=True)
class BatteryPackState:
    """Battery energy storage state and round-trip charge parameters."""

    stored_wh: float
    capacity_wh: float
    reserve_wh: float = 20.0
    charge_efficiency: float = 0.92


@dataclass(frozen=True)
class LoadProfile:
    """Continuous fixed-wing electrical power draw breakdown in watts."""

    propulsion_w: float
    avionics_w: float = 12.0
    payload_w: float = 5.0


@dataclass(frozen=True)
class NetEnergyBalance:
    """Instantaneous Wh/h energy balance and endurance forecast."""

    solar_power_w: float
    total_load_w: float
    net_power_w: float
    battery_rate_wh_per_h: float
    endurance_hours: float
    time_to_full_hours: float | None
    mode: EnduranceMode


def estimate_net_energy_balance(
    solar_power_w: float, load: LoadProfile, battery: BatteryPackState
) -> NetEnergyBalance:
    """Compute instantaneous net Wh/h balance, mode, and endurance hours."""
    vals = (
        solar_power_w, load.propulsion_w, load.avionics_w, load.payload_w,
        battery.stored_wh, battery.capacity_wh, battery.reserve_wh, battery.charge_efficiency,
    )
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("all energy balance inputs must be finite")
    if solar_power_w < 0.0 or min(load.propulsion_w, load.avionics_w, load.payload_w) < 0.0:
        raise ValueError("power values must be non-negative")
    if battery.capacity_wh <= 0.0 or not (0.0 <= battery.reserve_wh <= battery.capacity_wh):
        raise ValueError("invalid battery capacity or reserve bounds")
    if not (0.0 <= battery.stored_wh <= battery.capacity_wh) or not (0.0 < battery.charge_efficiency <= 1.0):
        raise ValueError("stored_wh must be in [0, capacity_wh] and charge_efficiency in (0, 1]")
    total_load = load.propulsion_w + load.avionics_w + load.payload_w
    net_w = solar_power_w - total_load
    if net_w > 0.0:
        charge_rate = net_w * battery.charge_efficiency
        full = battery.stored_wh >= battery.capacity_wh
        rate = 0.0 if full else charge_rate
        to_full = 0.0 if full else (battery.capacity_wh - battery.stored_wh) / charge_rate
        endurance = math.inf
    elif net_w < 0.0:
        rate = net_w
        to_full = None
        endurance = max(0.0, battery.stored_wh - battery.reserve_wh) / (-net_w)
    else:
        rate, to_full, endurance = 0.0, None, math.inf
    if solar_power_w <= 0.5 and net_w < 0.0:
        mode = EnduranceMode.NIGHT_DRAIN
    elif net_w > 1.0:
        mode = EnduranceMode.NET_SURPLUS
    elif net_w >= -1.0:
        mode = EnduranceMode.SUSTAINING
    else:
        mode = EnduranceMode.NET_DEFICIT
    return NetEnergyBalance(solar_power_w, total_load, net_w, rate, endurance, to_full, mode)


@dataclass(frozen=True)
class MissionSolarSegment:
    """Time-slice of solar, attitude, and electrical load conditions."""

    duration_hours: float
    irradiance: SolarIrradiance
    attitude: WingAttitude
    load: LoadProfile


@dataclass(frozen=True)
class MissionEnergyForecast:
    """Multi-segment solar endurance and reserve margin forecast."""

    final_stored_wh: float
    min_stored_wh: float
    total_solar_wh: float
    total_load_wh: float
    survives_above_reserve: bool
    depletion_hour: float | None


def forecast_mission_energy(
    segments: Sequence[MissionSolarSegment],
    battery: BatteryPackState,
    panel_cfg: SolarPanelConfig = SolarPanelConfig(),
) -> MissionEnergyForecast:
    """Project battery SoC trajectory and reserve survival over mission segments."""
    validate_solar_panel_config(panel_cfg)
    estimate_net_energy_balance(0.0, LoadProfile(0.0, 0.0, 0.0), battery)
    stored_wh, min_wh = battery.stored_wh, battery.stored_wh
    solar_wh, load_wh, elapsed_h = 0.0, 0.0, 0.0
    depletion_hour: float | None = None
    for seg in segments:
        if not math.isfinite(seg.duration_hours) or seg.duration_hours <= 0.0:
            raise ValueError("segment duration_hours must be positive and finite")
        solar_w = estimate_solar_power_w(seg.irradiance, seg.attitude, panel_cfg)
        cur_batt = BatteryPackState(stored_wh, battery.capacity_wh, battery.reserve_wh, battery.charge_efficiency)
        bal = estimate_net_energy_balance(solar_w, seg.load, cur_batt)
        solar_wh += solar_w * seg.duration_hours
        load_wh += bal.total_load_w * seg.duration_hours
        rate_wh_h = bal.net_power_w * battery.charge_efficiency if bal.net_power_w > 0.0 else bal.net_power_w
        next_wh = min(battery.capacity_wh, max(0.0, stored_wh + rate_wh_h * seg.duration_hours))
        if depletion_hour is None and next_wh < battery.reserve_wh and rate_wh_h < 0.0:
            depletion_hour = elapsed_h + max(0.0, stored_wh - battery.reserve_wh) / (-rate_wh_h)
        stored_wh = next_wh
        min_wh = min(min_wh, stored_wh)
        elapsed_h += seg.duration_hours
    return MissionEnergyForecast(stored_wh, min_wh, solar_wh, load_wh, min_wh >= battery.reserve_wh, depletion_hour)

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

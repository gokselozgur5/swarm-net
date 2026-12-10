"""Parity tests for the tick that snaps the leftover flyx range."""

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_flyxest import FlyxestInput, patrol_flyxest
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)

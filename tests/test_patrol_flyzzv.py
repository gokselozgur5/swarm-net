"""Parity tests for the order that leaves the handed flyzzu pose."""

from dataclasses import replace

import pytest

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_flyzzv import FlyzzvInput, patrol_flyzzv
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


def _gate():
    return BatteryGateConfig(0.20, 0.10, 0.001)


def _score():
    return SectorScorerConfig(2.0, 10.0, 0.5)


def _juicy():
    return SectorCandidate(2, 10.0, 10.0, 1.0)


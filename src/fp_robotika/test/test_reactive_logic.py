"""Unit tests for reactive obstacle avoidance sector logic."""

import math

from fp_robotika.reactive_avoider_node import (
    compute_reactive_command,
    compute_sector_distances,
    ReactiveConfig,
)


def test_sector_distances_detects_front_obstacle():
    ranges = [5.0] * 360
    # 0 deg is index 180 when angle_min = -pi, increment = pi/180
    ranges[180] = 0.42
    sectors = compute_sector_distances(
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=math.radians(1.0),
        range_min=0.1,
        range_max=10.0,
    )
    assert math.isclose(sectors['front'], 0.42, rel_tol=1e-3)
    assert sectors['left'] >= 4.9
    assert sectors['right'] >= 4.9


def test_reactive_command_triggers_recovery_when_blocked():
    cfg = ReactiveConfig()
    sectors = {
        'right': 2.0,
        'front_right': 1.5,
        'front': 0.35,
        'front_left': 2.5,
        'left': 3.0,
    }
    state, lin_x, ang_z = compute_reactive_command(sectors, cfg, 0.45, 0.0)
    assert state == 'EMERGENCY_RECOVERY'
    assert lin_x < 0.0
    assert ang_z > 0.0


def test_reactive_command_cruises_when_clear():
    cfg = ReactiveConfig()
    sectors = {
        'right': 4.0,
        'front_right': 4.0,
        'front': 4.0,
        'front_left': 4.0,
        'left': 4.0,
    }
    state, lin_x, ang_z = compute_reactive_command(sectors, cfg, 0.45, 0.1)
    assert state == 'CRUISE'
    assert math.isclose(lin_x, 0.45)
    assert math.isclose(ang_z, 0.1)

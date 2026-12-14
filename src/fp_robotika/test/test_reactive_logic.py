"""Unit tests for reactive obstacle avoidance sector logic and stateful FSM."""

import math

from fp_robotika.reactive_avoider_node import (
    compute_reactive_command,
    compute_sector_distances,
    ReactiveConfig,
    ReactiveSafetyController,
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


def test_avoid_left_when_front_right_blocked():
    cfg = ReactiveConfig()
    sectors = {
        'right': 0.8,
        'front_right': 0.45,
        'front': 1.0,
        'front_left': 2.5,
        'left': 2.8,
    }
    state, lin_x, ang_z = compute_reactive_command(sectors, cfg, 0.30, 0.0)
    assert state == 'AVOID_LEFT'
    assert 0.0 < lin_x <= cfg.cruise_speed
    assert math.isclose(ang_z, cfg.avoid_turn_speed)


def test_avoid_right_when_front_left_blocked():
    cfg = ReactiveConfig()
    sectors = {
        'right': 2.8,
        'front_right': 2.5,
        'front': 1.0,
        'front_left': 0.45,
        'left': 0.8,
    }
    state, lin_x, ang_z = compute_reactive_command(sectors, cfg, 0.30, 0.0)
    assert state == 'AVOID_RIGHT'
    assert 0.0 < lin_x <= cfg.cruise_speed
    assert math.isclose(ang_z, -cfg.avoid_turn_speed)


def test_follow_aisle_centering_correction():
    cfg = ReactiveConfig()
    sectors_closer_right = {
        'right': 0.8,
        'front_right': 2.5,
        'front': 3.5,
        'front_left': 2.5,
        'left': 1.4,
    }
    state, lin_x, ang_z = compute_reactive_command(sectors_closer_right, cfg, 0.28, 0.0)
    assert state == 'FOLLOW_AISLE'
    assert math.isclose(lin_x, 0.28)
    assert 0.0 < ang_z <= cfg.avoid_turn_speed

    sectors_closer_left = {
        'right': 1.5,
        'front_right': 2.5,
        'front': 3.5,
        'front_left': 2.5,
        'left': 0.7,
    }
    state2, _, ang_z2 = compute_reactive_command(sectors_closer_left, cfg, 0.28, 0.0)
    assert state2 == 'FOLLOW_AISLE'
    assert -cfg.avoid_turn_speed <= ang_z2 < 0.0


def test_hold_stop_when_nominal_zero_and_clear():
    cfg = ReactiveConfig()
    sectors = {
        'right': 3.0,
        'front_right': 3.0,
        'front': 3.0,
        'front_left': 3.0,
        'left': 3.0,
    }
    state, lin_x, ang_z = compute_reactive_command(sectors, cfg, 0.0, 0.0)
    assert state == 'HOLD_STOP'
    assert lin_x == 0.0
    assert ang_z == 0.0


def test_sector_distances_handles_nan_inf_and_rank():
    # Test [0, 2*pi] sweep with NaN, +/-inf, out-of-range, and single-ray noise.
    ranges = [float('nan')] * 360
    for deg in range(360):
        if deg % 3 == 0:
            ranges[deg] = float('inf')
        elif deg % 5 == 0:
            ranges[deg] = float('-inf')
        else:
            ranges[deg] = 4.0

    # Inject one close outlier ray in front (0 deg) and three real hits at ~1.2 m.
    ranges[0] = 0.25
    ranges[1] = 1.20
    ranges[2] = 1.22
    ranges[359] = 1.25
    # Out-of-range hits must be ignored.
    ranges[3] = 0.01
    ranges[4] = 99.0

    sectors_rank1 = compute_sector_distances(
        ranges=ranges,
        angle_min=0.0,
        angle_increment=math.radians(1.0),
        range_min=0.12,
        range_max=12.0,
        min_hit_rank=1,
    )
    assert math.isclose(sectors_rank1['front'], 0.25, rel_tol=1e-3)

    sectors_rank3 = compute_sector_distances(
        ranges=ranges,
        angle_min=0.0,
        angle_increment=math.radians(1.0),
        range_min=0.12,
        range_max=12.0,
        min_hit_rank=3,
    )
    assert math.isclose(sectors_rank3['front'], 1.22, rel_tol=1e-3)


def test_stateful_controller_hysteresis_and_slew():
    cfg = ReactiveConfig()
    controller = ReactiveSafetyController(cfg)

    blocked_right = {
        'right': 0.7,
        'front_right': 0.45,
        'front': 1.0,
        'front_left': 2.5,
        'left': 2.5,
    }
    state1, lin1, ang1 = controller.step(blocked_right, 0.30, 0.0, dt=0.05)
    assert state1 == 'AVOID_LEFT'
    # Angular slew rate limits single 50 ms step jump to <= max_angular_accel * dt.
    assert 0.0 < ang1 <= cfg.max_angular_accel * 0.05 + 1e-6
    assert abs(lin1) <= cfg.max_linear_accel * 0.05 + 1e-6

    # Even if opposite side suddenly reads tighter before min_avoid_duration elapses,
    # controller stays committed to AVOID_LEFT (anti-oscillation hysteresis).
    flipped = {
        'right': 2.5,
        'front_right': 2.5,
        'front': 1.0,
        'front_left': 0.45,
        'left': 0.7,
    }
    state2, _, ang2 = controller.step(flipped, 0.30, 0.0, dt=0.05)
    assert state2 == 'AVOID_LEFT'
    assert ang2 > ang1

#!/usr/bin/env python3
"""Reactive obstacle avoidance and aisle-following node for warehouse quadruped."""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


@dataclass
class ReactiveConfig:
    """Configuration thresholds for reactive obstacle avoidance."""

    cruise_speed: float = 0.30
    avoid_turn_speed: float = 0.50
    backup_speed: float = -0.18
    front_stop_dist: float = 0.60
    front_slow_dist: float = 1.30
    front_clear_dist: float = 1.60
    side_clearance_dist: float = 0.55
    aisle_detect_dist: float = 1.70
    wall_follow_gain: float = 0.45
    smoothing_alpha: float = 0.35
    max_linear_accel: float = 0.75
    max_angular_accel: float = 1.50
    min_avoid_duration: float = 0.85
    min_recovery_duration: float = 0.65
    recovery_clear_margin: float = 0.25
    lidar_min_hit_rank: int = 3
    scan_timeout_sec: float = 1.0


def _robust_sector_min(hits: List[float], range_max: float, min_hit_rank: int) -> float:
    """Return the k-th smallest valid hit distance in a sector to reject single-ray noise."""
    if not hits:
        return range_max
    rank = max(1, min_hit_rank)
    hits.sort()
    if len(hits) >= rank:
        return hits[rank - 1]
    return hits[0]


def _clamp_slew(current: float, target: float, max_rate: float, dt: float) -> float:
    """Clamp per-step velocity change to protect quadruped gait stability."""
    if max_rate <= 0.0 or dt <= 0.0:
        return target
    max_delta = max_rate * dt
    delta = target - current
    if delta > max_delta:
        return current + max_delta
    if delta < -max_delta:
        return current - max_delta
    return target


def _compute_avoid_linear(
    nominal_linear: float,
    front: float,
    stop_dist: float,
    ref_dist: float,
    cfg: ReactiveConfig,
) -> float:
    """Scale forward speed safely during avoidance while respecting reverse recovery intent."""
    if nominal_linear < 0.0:
        return max(cfg.backup_speed, nominal_linear)
    speed_scale = max(
        0.15,
        min(1.0, (front - stop_dist) / max(ref_dist - stop_dist, 0.05)),
    )
    return min(nominal_linear, cfg.cruise_speed) * speed_scale


def compute_sector_distances(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    min_hit_rank: int = 1,
) -> Dict[str, float]:
    """Compute robust minimum valid distance in five robot-relative LiDAR sectors."""
    sector_hits: Dict[str, List[float]] = {
        'right': [],
        'front_right': [],
        'front': [],
        'front_left': [],
        'left': [],
    }

    if angle_increment == 0.0:
        return {name: range_max for name in sector_hits}

    min_valid_dist = max(range_min, 0.05)
    for idx, dist in enumerate(ranges):
        if math.isnan(dist) or math.isinf(dist):
            continue
        if dist < min_valid_dist or dist > range_max:
            continue

        raw_angle = angle_min + idx * angle_increment
        angle = math.atan2(math.sin(raw_angle), math.cos(raw_angle))
        deg = math.degrees(angle)

        if -25.0 <= deg <= 25.0:
            sector_hits['front'].append(dist)
        elif 25.0 < deg <= 65.0:
            sector_hits['front_left'].append(dist)
        elif -65.0 <= deg < -25.0:
            sector_hits['front_right'].append(dist)
        elif 65.0 < deg <= 115.0:
            sector_hits['left'].append(dist)
        elif -115.0 <= deg < -65.0:
            sector_hits['right'].append(dist)

    return {
        name: _robust_sector_min(hits, range_max, min_hit_rank)
        for name, hits in sector_hits.items()
    }


def compute_reactive_command(
    sectors: Dict[str, float],
    cfg: ReactiveConfig,
    nominal_linear: float,
    nominal_angular: float,
) -> Tuple[str, float, float]:
    """Select stateless reactive state and target (linear_x, angular_z) command."""
    front = sectors['front']
    front_left = sectors['front_left']
    front_right = sectors['front_right']
    left = sectors['left']
    right = sectors['right']

    left_space = min(front_left, left)
    right_space = min(front_right, right)

    if front < cfg.front_stop_dist:
        turn_dir = 1.0 if left_space >= right_space else -1.0
        return ('EMERGENCY_RECOVERY', cfg.backup_speed, turn_dir * cfg.avoid_turn_speed)

    if abs(nominal_linear) < 1e-3 and abs(nominal_angular) < 1e-3:
        return ('HOLD_STOP', 0.0, 0.0)

    if front < cfg.front_slow_dist or min(front_left, front_right) < cfg.side_clearance_dist:
        linear_x = _compute_avoid_linear(
            nominal_linear, front, cfg.front_stop_dist, cfg.front_slow_dist, cfg
        )
        if left_space >= right_space:
            return ('AVOID_LEFT', linear_x, cfg.avoid_turn_speed)
        return ('AVOID_RIGHT', linear_x, -cfg.avoid_turn_speed)

    if left < cfg.aisle_detect_dist and right < cfg.aisle_detect_dist:
        centering_error = left - right
        angular_z = max(
            -cfg.avoid_turn_speed,
            min(cfg.avoid_turn_speed, nominal_angular + cfg.wall_follow_gain * centering_error),
        )
        return ('FOLLOW_AISLE', nominal_linear, angular_z)

    return ('CRUISE', nominal_linear, nominal_angular)


class ReactiveSafetyController:
    """Stateful reactive controller with turn hysteresis and quadruped slew-rate limits."""

    def __init__(self, cfg: ReactiveConfig) -> None:
        self.cfg = cfg
        self.state = 'WAIT_SCAN'
        self.committed_turn_dir = 0.0
        self.state_elapsed = 0.0
        self.filtered_linear = 0.0
        self.filtered_angular = 0.0

    def reset_velocity(self) -> None:
        """Immediately zero smoothed velocity outputs (e.g., on scan timeout or pause)."""
        self.filtered_linear = 0.0
        self.filtered_angular = 0.0
        self.committed_turn_dir = 0.0
        self.state_elapsed = 0.0

    def step(
        self,
        sectors: Dict[str, float],
        nominal_linear: float,
        nominal_angular: float,
        dt: float,
    ) -> Tuple[str, float, float]:
        """Advance stateful reactive FSM and return smoothed (state, linear_x, angular_z)."""
        cfg = self.cfg
        front = sectors['front']
        front_left = sectors['front_left']
        front_right = sectors['front_right']
        left = sectors['left']
        right = sectors['right']

        left_space = min(front_left, left)
        right_space = min(front_right, right)
        side_clear_dist = cfg.side_clearance_dist + 0.15
        is_stop_intent = abs(nominal_linear) < 1e-3 and abs(nominal_angular) < 1e-3

        next_state = self.state
        target_linear = nominal_linear
        target_angular = nominal_angular

        if front < cfg.front_stop_dist:
            if self.state != 'EMERGENCY_RECOVERY' or self.committed_turn_dir == 0.0:
                self.committed_turn_dir = 1.0 if left_space >= right_space else -1.0
                self.state_elapsed = 0.0
            next_state = 'EMERGENCY_RECOVERY'
            target_linear = cfg.backup_speed
            target_angular = self.committed_turn_dir * cfg.avoid_turn_speed

        elif is_stop_intent:
            self.committed_turn_dir = 0.0
            next_state = 'HOLD_STOP'
            target_linear = 0.0
            target_angular = 0.0

        elif self.state == 'EMERGENCY_RECOVERY' and (
            self.state_elapsed < cfg.min_recovery_duration
            or front < cfg.front_stop_dist + cfg.recovery_clear_margin
        ):
            next_state = 'EMERGENCY_RECOVERY'
            target_linear = cfg.backup_speed if front < cfg.front_stop_dist + 0.10 else 0.0
            target_angular = self.committed_turn_dir * cfg.avoid_turn_speed

        elif self.state in ('AVOID_LEFT', 'AVOID_RIGHT') and (
            self.state_elapsed < cfg.min_avoid_duration
            or front < cfg.front_clear_dist
            or min(front_left, front_right) < side_clear_dist
        ):
            next_state = self.state
            target_linear = _compute_avoid_linear(
                nominal_linear, front, cfg.front_stop_dist, cfg.front_clear_dist, cfg
            )
            target_angular = self.committed_turn_dir * cfg.avoid_turn_speed

        elif front < cfg.front_slow_dist or min(front_left, front_right) < cfg.side_clearance_dist:
            self.committed_turn_dir = 1.0 if left_space >= right_space else -1.0
            self.state_elapsed = 0.0
            next_state = 'AVOID_LEFT' if self.committed_turn_dir > 0.0 else 'AVOID_RIGHT'
            target_linear = _compute_avoid_linear(
                nominal_linear, front, cfg.front_stop_dist, cfg.front_slow_dist, cfg
            )
            target_angular = self.committed_turn_dir * cfg.avoid_turn_speed

        else:
            self.committed_turn_dir = 0.0
            next_state, target_linear, target_angular = compute_reactive_command(
                sectors, cfg, nominal_linear, nominal_angular
            )

        if next_state == self.state:
            self.state_elapsed += max(dt, 0.0)
        else:
            self.state = next_state
            self.state_elapsed = 0.0

        alpha = cfg.smoothing_alpha
        ema_linear = alpha * target_linear + (1.0 - alpha) * self.filtered_linear
        ema_angular = alpha * target_angular + (1.0 - alpha) * self.filtered_angular

        self.filtered_linear = _clamp_slew(
            self.filtered_linear, ema_linear, cfg.max_linear_accel, dt
        )
        self.filtered_angular = _clamp_slew(
            self.filtered_angular, ema_angular, cfg.max_angular_accel, dt
        )

        return (self.state, self.filtered_linear, self.filtered_angular)


class ReactiveAvoiderNode(Node):
    """ROS 2 node implementing reactive obstacle avoidance and safety arbitration."""

    def __init__(self) -> None:
        super().__init__('reactive_avoider_node')

        self.declare_parameter('enabled', True)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('mission_cmd_topic', '/mission_cmd_vel')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('use_mission_input', True)
        self.declare_parameter('cruise_speed', 0.30)
        self.declare_parameter('avoid_turn_speed', 0.50)
        self.declare_parameter('backup_speed', -0.18)
        self.declare_parameter('front_stop_dist', 0.60)
        self.declare_parameter('front_slow_dist', 1.30)
        self.declare_parameter('front_clear_dist', 1.60)
        self.declare_parameter('side_clearance_dist', 0.55)
        self.declare_parameter('aisle_detect_dist', 1.70)
        self.declare_parameter('wall_follow_gain', 0.45)
        self.declare_parameter('smoothing_alpha', 0.35)
        self.declare_parameter('max_linear_accel', 0.75)
        self.declare_parameter('max_angular_accel', 1.50)
        self.declare_parameter('min_avoid_duration', 0.85)
        self.declare_parameter('min_recovery_duration', 0.65)
        self.declare_parameter('recovery_clear_margin', 0.25)
        self.declare_parameter('lidar_min_hit_rank', 3)
        self.declare_parameter('scan_timeout_sec', 1.0)
        self.declare_parameter('diagnostics_period_sec', 5.0)
        self.declare_parameter('control_rate_hz', 20.0)

        self.enabled = bool(self.get_parameter('enabled').value)
        self.use_mission_input = bool(self.get_parameter('use_mission_input').value)
        self.cfg = self._build_config_from_params()

        scan_topic = str(self.get_parameter('scan_topic').value)
        mission_cmd_topic = str(self.get_parameter('mission_cmd_topic').value)
        cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.diagnostics_period_sec = max(
            1.0, float(self.get_parameter('diagnostics_period_sec').value)
        )
        self.control_dt = 1.0 / max(control_rate_hz, 1.0)

        self.controller = ReactiveSafetyController(self.cfg)
        self.latest_sectors: Optional[Dict[str, float]] = None
        self.last_scan_time = None
        self.last_diag_time = self.get_clock().now()
        self.mission_twist = Twist()
        self.mission_twist_time = self.get_clock().now()
        self.current_state = 'WAIT_SCAN'

        self.scan_sub = self.create_subscription(
            LaserScan,
            scan_topic,
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.mission_sub = self.create_subscription(
            Twist,
            mission_cmd_topic,
            self._on_mission_cmd,
            10,
        )
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.state_pub = self.create_publisher(String, '/reactive_state', 10)

        self.add_on_set_parameters_callback(self._on_parameters_set)
        self.timer = self.create_timer(self.control_dt, self._control_loop)
        self.get_logger().info(
            f'ReactiveAvoiderNode started (scan={scan_topic}, cmd_vel={cmd_vel_topic})'
        )

    def _build_config_from_params(
        self, overrides: Optional[Dict[str, object]] = None
    ) -> ReactiveConfig:
        vals = overrides or {}

        def _get(name: str):
            return vals[name] if name in vals else self.get_parameter(name).value

        front_stop = max(0.20, float(_get('front_stop_dist')))
        front_slow = max(front_stop + 0.15, float(_get('front_slow_dist')))
        front_clear = max(front_slow + 0.10, float(_get('front_clear_dist')))
        smoothing_alpha = min(1.0, max(0.05, float(_get('smoothing_alpha'))))

        return ReactiveConfig(
            cruise_speed=float(_get('cruise_speed')),
            avoid_turn_speed=float(_get('avoid_turn_speed')),
            backup_speed=float(_get('backup_speed')),
            front_stop_dist=front_stop,
            front_slow_dist=front_slow,
            front_clear_dist=front_clear,
            side_clearance_dist=float(_get('side_clearance_dist')),
            aisle_detect_dist=float(_get('aisle_detect_dist')),
            wall_follow_gain=float(_get('wall_follow_gain')),
            smoothing_alpha=smoothing_alpha,
            max_linear_accel=float(_get('max_linear_accel')),
            max_angular_accel=float(_get('max_angular_accel')),
            min_avoid_duration=float(_get('min_avoid_duration')),
            min_recovery_duration=float(_get('min_recovery_duration')),
            recovery_clear_margin=float(_get('recovery_clear_margin')),
            lidar_min_hit_rank=max(1, int(_get('lidar_min_hit_rank'))),
            scan_timeout_sec=max(0.2, float(_get('scan_timeout_sec'))),
        )

    def _on_parameters_set(self, params: List[Parameter]) -> SetParametersResult:
        overrides = {param.name: param.value for param in params}
        try:
            new_cfg = self._build_config_from_params(overrides)
            if 'enabled' in overrides:
                self.enabled = bool(overrides['enabled'])
                if not self.enabled:
                    self.controller.reset_velocity()
                    self.cmd_pub.publish(Twist())
            if 'use_mission_input' in overrides:
                self.use_mission_input = bool(overrides['use_mission_input'])
            if 'diagnostics_period_sec' in overrides:
                self.diagnostics_period_sec = max(1.0, float(overrides['diagnostics_period_sec']))
            self.cfg = new_cfg
            self.controller.cfg = new_cfg
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))

        self.get_logger().info(f'Updated runtime parameters: {sorted(overrides.keys())}')
        return SetParametersResult(successful=True)

    def _on_scan(self, msg: LaserScan) -> None:
        self.latest_sectors = compute_sector_distances(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            min_hit_rank=self.cfg.lidar_min_hit_rank,
        )
        self.last_scan_time = self.get_clock().now()

    def _on_mission_cmd(self, msg: Twist) -> None:
        self.mission_twist = msg
        self.mission_twist_time = self.get_clock().now()

    def _publish_state(self, state: str, detail: str = '') -> None:
        if state != self.current_state:
            suffix = f' ({detail})' if detail else ''
            self.get_logger().info(f'State transition: {self.current_state} -> {state}{suffix}')
            self.current_state = state

        state_msg = String()
        state_msg.data = self.current_state
        self.state_pub.publish(state_msg)

    def _control_loop(self) -> None:
        if not self.enabled:
            self._publish_state('DISABLED')
            return

        if self.latest_sectors is None or self.last_scan_time is None:
            self._publish_state('WAIT_SCAN')
            return

        now = self.get_clock().now()
        scan_age = (now - self.last_scan_time).nanoseconds * 1e-9
        if scan_age > self.cfg.scan_timeout_sec:
            self.controller.reset_velocity()
            self.cmd_pub.publish(Twist())
            self._publish_state('SCAN_TIMEOUT', f'age={scan_age:.2f}s')
            return

        mission_age = (now - self.mission_twist_time).nanoseconds * 1e-9

        if self.use_mission_input and mission_age < 1.0:
            nominal_linear = self.mission_twist.linear.x
            nominal_angular = self.mission_twist.angular.z
        else:
            nominal_linear = self.cfg.cruise_speed
            nominal_angular = 0.0

        state, linear_x, angular_z = self.controller.step(
            self.latest_sectors,
            nominal_linear,
            nominal_angular,
            self.control_dt,
        )

        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        self.cmd_pub.publish(cmd)

        self._publish_state(state, f'front={self.latest_sectors["front"]:.2f}m')
        self._log_diagnostics(now, state, linear_x, angular_z)

    def _log_diagnostics(
        self,
        now,
        state: str,
        linear_x: float,
        angular_z: float,
    ) -> None:
        if self.latest_sectors is None:
            return
        elapsed = (now - self.last_diag_time).nanoseconds * 1e-9
        if elapsed < self.diagnostics_period_sec:
            return
        self.last_diag_time = now
        self.get_logger().info(
            f'[diag] state={state} '
            f'front={self.latest_sectors["front"]:.2f}m '
            f'left={self.latest_sectors["left"]:.2f}m '
            f'right={self.latest_sectors["right"]:.2f}m '
            f'cmd=(v={linear_x:.2f}, w={angular_z:.2f})'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ReactiveAvoiderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Jazzy's SIGINT handler may already have shut the context down; publishing then raises.
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

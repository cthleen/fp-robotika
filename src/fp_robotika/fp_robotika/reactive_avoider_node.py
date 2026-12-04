#!/usr/bin/env python3
"""Reactive obstacle avoidance and aisle-following node for warehouse quadruped."""

from dataclasses import dataclass
import math
from typing import Dict, Sequence, Tuple

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


@dataclass
class ReactiveConfig:
    """Configuration thresholds for reactive obstacle avoidance."""

    cruise_speed: float = 0.45
    avoid_turn_speed: float = 0.65
    backup_speed: float = -0.18
    front_stop_dist: float = 0.55
    front_slow_dist: float = 1.25
    side_clearance_dist: float = 0.75
    wall_follow_gain: float = 0.45
    smoothing_alpha: float = 0.35


def compute_sector_distances(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
) -> Dict[str, float]:
    """Compute minimum valid distance in five robot-relative LiDAR sectors."""
    sectors = {
        'right': range_max,
        'front_right': range_max,
        'front': range_max,
        'front_left': range_max,
        'left': range_max,
    }

    if angle_increment == 0.0:
        return sectors

    for idx, dist in enumerate(ranges):
        if math.isnan(dist) or math.isinf(dist):
            continue
        if dist < max(range_min, 0.05) or dist > range_max:
            continue

        raw_angle = angle_min + idx * angle_increment
        angle = math.atan2(math.sin(raw_angle), math.cos(raw_angle))
        deg = math.degrees(angle)

        if -25.0 <= deg <= 25.0:
            sectors['front'] = min(sectors['front'], dist)
        elif 25.0 < deg <= 65.0:
            sectors['front_left'] = min(sectors['front_left'], dist)
        elif -65.0 <= deg < -25.0:
            sectors['front_right'] = min(sectors['front_right'], dist)
        elif 65.0 < deg <= 115.0:
            sectors['left'] = min(sectors['left'], dist)
        elif -115.0 <= deg < -65.0:
            sectors['right'] = min(sectors['right'], dist)

    return sectors


def compute_reactive_command(
    sectors: Dict[str, float],
    cfg: ReactiveConfig,
    nominal_linear: float,
    nominal_angular: float,
) -> Tuple[str, float, float]:
    """Select reactive state and target (linear_x, angular_z) command."""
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

    if front < cfg.front_slow_dist or min(front_left, front_right) < cfg.side_clearance_dist:
        speed_scale = max(
            0.15,
            (front - cfg.front_stop_dist) / max(cfg.front_slow_dist - cfg.front_stop_dist, 0.05),
        )
        linear_x = min(nominal_linear, cfg.cruise_speed) * speed_scale
        if left_space >= right_space:
            return ('AVOID_LEFT', linear_x, cfg.avoid_turn_speed)
        return ('AVOID_RIGHT', linear_x, -cfg.avoid_turn_speed)

    if left < 1.6 and right < 1.6:
        centering_error = left - right
        angular_z = max(
            -cfg.avoid_turn_speed,
            min(cfg.avoid_turn_speed, nominal_angular + cfg.wall_follow_gain * centering_error),
        )
        return ('FOLLOW_AISLE', nominal_linear, angular_z)

    return ('CRUISE', nominal_linear, nominal_angular)


class ReactiveAvoiderNode(Node):
    """ROS 2 node implementing reactive obstacle avoidance and safety arbitration."""

    def __init__(self) -> None:
        super().__init__('reactive_avoider_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('mission_cmd_topic', '/mission_cmd_vel')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('use_mission_input', True)
        self.declare_parameter('cruise_speed', 0.45)
        self.declare_parameter('avoid_turn_speed', 0.65)
        self.declare_parameter('backup_speed', -0.18)
        self.declare_parameter('front_stop_dist', 0.55)
        self.declare_parameter('front_slow_dist', 1.25)
        self.declare_parameter('side_clearance_dist', 0.75)
        self.declare_parameter('wall_follow_gain', 0.45)
        self.declare_parameter('smoothing_alpha', 0.35)
        self.declare_parameter('control_rate_hz', 20.0)

        self.cfg = ReactiveConfig(
            cruise_speed=float(self.get_parameter('cruise_speed').value),
            avoid_turn_speed=float(self.get_parameter('avoid_turn_speed').value),
            backup_speed=float(self.get_parameter('backup_speed').value),
            front_stop_dist=float(self.get_parameter('front_stop_dist').value),
            front_slow_dist=float(self.get_parameter('front_slow_dist').value),
            side_clearance_dist=float(self.get_parameter('side_clearance_dist').value),
            wall_follow_gain=float(self.get_parameter('wall_follow_gain').value),
            smoothing_alpha=float(self.get_parameter('smoothing_alpha').value),
        )

        self.use_mission_input = bool(self.get_parameter('use_mission_input').value)
        scan_topic = str(self.get_parameter('scan_topic').value)
        mission_cmd_topic = str(self.get_parameter('mission_cmd_topic').value)
        cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        control_rate_hz = float(self.get_parameter('control_rate_hz').value)

        self.latest_sectors: Dict[str, float] | None = None
        self.mission_twist = Twist()
        self.mission_twist_time = self.get_clock().now()
        self.filtered_linear = 0.0
        self.filtered_angular = 0.0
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

        self.timer = self.create_timer(1.0 / max(control_rate_hz, 1.0), self._control_loop)
        self.get_logger().info(
            f'ReactiveAvoiderNode started (scan={scan_topic}, cmd_vel={cmd_vel_topic})'
        )

    def _on_scan(self, msg: LaserScan) -> None:
        self.latest_sectors = compute_sector_distances(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
        )

    def _on_mission_cmd(self, msg: Twist) -> None:
        self.mission_twist = msg
        self.mission_twist_time = self.get_clock().now()

    def _control_loop(self) -> None:
        if self.latest_sectors is None:
            return

        now = self.get_clock().now()
        mission_age = (now - self.mission_twist_time).nanoseconds * 1e-9

        if self.use_mission_input and mission_age < 1.0:
            nominal_linear = self.mission_twist.linear.x
            nominal_angular = self.mission_twist.angular.z
        else:
            nominal_linear = self.cfg.cruise_speed
            nominal_angular = 0.0

        state, target_linear, target_angular = compute_reactive_command(
            self.latest_sectors,
            self.cfg,
            nominal_linear,
            nominal_angular,
        )

        alpha = self.cfg.smoothing_alpha
        self.filtered_linear = alpha * target_linear + (1.0 - alpha) * self.filtered_linear
        self.filtered_angular = alpha * target_angular + (1.0 - alpha) * self.filtered_angular

        cmd = Twist()
        cmd.linear.x = self.filtered_linear
        cmd.angular.z = self.filtered_angular
        self.cmd_pub.publish(cmd)

        if state != self.current_state:
            self.get_logger().info(
                f'State transition: {self.current_state} -> {state} '
                f'(front={self.latest_sectors["front"]:.2f}m)'
            )
            self.current_state = state

        state_msg = String()
        state_msg.data = self.current_state
        self.state_pub.publish(state_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ReactiveAvoiderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

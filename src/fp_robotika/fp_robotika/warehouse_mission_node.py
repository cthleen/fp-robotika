#!/usr/bin/env python3
"""Warehouse patrol mission coordinator with stuck detection and RViz markers."""

import math
from typing import List, Tuple

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw angle (radians) from quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class WarehouseMissionNode(Node):
    """Generates waypoint patrol velocity commands and monitors robot progress."""

    def __init__(self) -> None:
        super().__init__('warehouse_mission_node')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('mission_cmd_topic', '/mission_cmd_vel')
        self.declare_parameter('patrol_speed', 0.45)
        self.declare_parameter('max_angular_speed', 0.65)
        self.declare_parameter('heading_kp', 1.1)
        self.declare_parameter('goal_tolerance', 0.75)
        self.declare_parameter('stuck_timeout_sec', 6.0)
        self.declare_parameter('stuck_min_displacement', 0.15)
        self.declare_parameter('loop_patrol', True)
        self.declare_parameter(
            'waypoints_flat',
            [-6.0, -2.5, -1.0, -4.2, 5.5, -4.2, 5.5, -0.5, -1.5, 4.0, -6.0, 2.5],
        )

        self.patrol_speed = float(self.get_parameter('patrol_speed').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.heading_kp = float(self.get_parameter('heading_kp').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.stuck_timeout_sec = float(self.get_parameter('stuck_timeout_sec').value)
        self.stuck_min_displacement = float(self.get_parameter('stuck_min_displacement').value)
        self.loop_patrol = bool(self.get_parameter('loop_patrol').value)

        flat_coords = list(self.get_parameter('waypoints_flat').value)
        self.waypoints: List[Tuple[float, float]] = [
            (float(flat_coords[i]), float(flat_coords[i + 1]))
            for i in range(0, len(flat_coords) - 1, 2)
        ]

        self.current_wp_idx = 0
        self.robot_pose: Tuple[float, float, float] | None = None
        self.last_progress_pos: Tuple[float, float] | None = None
        self.last_progress_time = self.get_clock().now()
        self.recovery_until = self.get_clock().now()
        self.reactive_state = 'UNKNOWN'

        odom_topic = str(self.get_parameter('odom_topic').value)
        mission_cmd_topic = str(self.get_parameter('mission_cmd_topic').value)

        self.odom_sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self.state_sub = self.create_subscription(
            String, '/reactive_state', self._on_reactive_state, 10
        )
        self.cmd_pub = self.create_publisher(Twist, mission_cmd_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission_markers', 10)

        self.control_timer = self.create_timer(0.1, self._step_mission)
        self.marker_timer = self.create_timer(1.0, self._publish_markers)
        self.get_logger().info(
            f'WarehouseMissionNode started with {len(self.waypoints)} patrol waypoints'
        )

    def _on_odom(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        self.robot_pose = (pos.x, pos.y, yaw)

        now = self.get_clock().now()
        if self.last_progress_pos is None:
            self.last_progress_pos = (pos.x, pos.y)
            self.last_progress_time = now
            return

        moved = math.hypot(
            pos.x - self.last_progress_pos[0],
            pos.y - self.last_progress_pos[1],
        )
        if moved >= self.stuck_min_displacement:
            self.last_progress_pos = (pos.x, pos.y)
            self.last_progress_time = now

    def _on_reactive_state(self, msg: String) -> None:
        self.reactive_state = msg.data

    def _step_mission(self) -> None:
        if self.robot_pose is None or not self.waypoints:
            return

        now = self.get_clock().now()
        if now < self.recovery_until:
            recovery_cmd = Twist()
            recovery_cmd.linear.x = -0.15
            recovery_cmd.angular.z = 0.55
            self.cmd_pub.publish(recovery_cmd)
            return

        stuck_elapsed = (now - self.last_progress_time).nanoseconds * 1e-9
        if stuck_elapsed > self.stuck_timeout_sec:
            self.get_logger().warn(
                f'Robot stuck near waypoint {self.current_wp_idx} for {stuck_elapsed:.1f}s; '
                'triggering recovery maneuver.'
            )
            self.recovery_until = now + rclpy.duration.Duration(seconds=2.0)
            self.last_progress_time = now
            return

        rx, ry, ryaw = self.robot_pose
        gx, gy = self.waypoints[self.current_wp_idx]
        dist = math.hypot(gx - rx, gy - ry)

        if dist <= self.goal_tolerance:
            self.get_logger().info(
                f'Reached warehouse waypoint #{self.current_wp_idx} ({gx:.1f}, {gy:.1f})'
            )
            if self.current_wp_idx + 1 < len(self.waypoints):
                self.current_wp_idx += 1
            elif self.loop_patrol:
                self.current_wp_idx = 0
            else:
                self.cmd_pub.publish(Twist())
                return
            gx, gy = self.waypoints[self.current_wp_idx]

        desired_yaw = math.atan2(gy - ry, gx - rx)
        yaw_error = normalize_angle(desired_yaw - ryaw)

        cmd = Twist()
        cmd.angular.z = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, self.heading_kp * yaw_error),
        )
        alignment_factor = max(0.2, math.cos(yaw_error))
        cmd.linear.x = self.patrol_speed * alignment_factor
        self.cmd_pub.publish(cmd)

    def _publish_markers(self) -> None:
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        for idx, (wx, wy) in enumerate(self.waypoints):
            marker = Marker()
            marker.header.frame_id = 'odom'
            marker.header.stamp = stamp
            marker.ns = 'warehouse_patrol'
            marker.id = idx
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = wx
            marker.pose.position.y = wy
            marker.pose.position.z = 0.2
            marker.scale.x = 0.45
            marker.scale.y = 0.45
            marker.scale.z = 0.4
            marker.color.a = 0.85

            if idx == self.current_wp_idx:
                marker.color.r = 0.1
                marker.color.g = 0.9
                marker.color.b = 0.2
            else:
                marker.color.r = 0.2
                marker.color.g = 0.5
                marker.color.b = 0.95

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WarehouseMissionNode()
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

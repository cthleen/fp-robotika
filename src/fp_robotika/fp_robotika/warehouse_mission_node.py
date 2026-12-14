#!/usr/bin/env python3
"""Warehouse patrol mission coordinator with stuck recovery and RViz markers."""

import math
from typing import List, Optional, Set, Tuple

from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray

AVOIDING_STATES = frozenset({'AVOID_LEFT', 'AVOID_RIGHT', 'EMERGENCY_RECOVERY'})

DEFAULT_WAYPOINTS_FLAT = [
    -6.0, -2.5,
    -0.5, -4.2,
    9.3, -3.0,
    9.3, 1.7,
    7.2, 4.0,
    -1.2, 4.0,
    -1.5, 6.2,
    -7.0, 6.2,
    -7.6, 3.6,
    -10.9, 2.8,
    -10.9, -1.9,
]

DEFAULT_WAYPOINT_NAMES = [
    'WP0: Loading Dock',
    'WP1: South Aisle',
    'WP2: East Bay',
    'WP3: Pump Approach',
    'WP4: Mezzanine Front',
    'WP5: Stair Landing',
    'WP6: North Aisle',
    'WP7: Receiving',
    'WP8: Stair Entrance',
    'WP9: West Bay',
    'WP10: Pallet Exit',
]


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw angle (radians) from quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def compute_approach_speed_scale(
    distance: float,
    slowdown_distance: float,
    min_scale: float = 0.35,
) -> float:
    """Compute proportional linear speed scale when approaching a waypoint."""
    if slowdown_distance <= 0.0 or distance >= slowdown_distance:
        return 1.0
    ratio = max(0.0, distance / slowdown_distance)
    return max(min_scale, min(1.0, ratio))


def recovery_turn_direction(attempt_number: int) -> float:
    """Alternate recovery turn direction: +1.0 (left) on odd attempts, -1.0 (right) on even."""
    return 1.0 if attempt_number % 2 == 1 else -1.0


class WarehouseMissionNode(Node):
    """Generates waypoint patrol velocity commands, stuck recovery, and RViz markers."""

    def __init__(self) -> None:
        super().__init__('warehouse_mission_node')

        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        mission_cmd_topic = self.declare_parameter('mission_cmd_topic', '/mission_cmd_vel').value
        mission_status_topic = self.declare_parameter(
            'mission_status_topic', '/mission_status'
        ).value
        self.marker_frame_id = self.declare_parameter('marker_frame_id', 'odom').value
        self.patrol_speed = self.declare_parameter('patrol_speed', 0.30).value
        self.max_angular_speed = self.declare_parameter('max_angular_speed', 0.50).value
        self.heading_kp = self.declare_parameter('heading_kp', 1.1).value
        self.goal_tolerance = self.declare_parameter('goal_tolerance', 0.5).value
        self.slowdown_distance = self.declare_parameter('slowdown_distance', 1.5).value
        self.min_approach_speed_ratio = self.declare_parameter(
            'min_approach_speed_ratio', 0.35
        ).value
        self.odom_timeout_sec = self.declare_parameter('odom_timeout_sec', 1.0).value
        self.stuck_timeout_sec = self.declare_parameter('stuck_timeout_sec', 6.0).value
        self.avoid_stuck_grace_sec = self.declare_parameter('avoid_stuck_grace_sec', 2.5).value
        self.stuck_min_displacement = self.declare_parameter(
            'stuck_min_displacement', 0.15
        ).value
        self.max_recovery_attempts = self.declare_parameter('max_recovery_attempts', 3).value
        self.recovery_duration_sec = self.declare_parameter('recovery_duration_sec', 2.0).value
        self.recovery_linear_speed = self.declare_parameter('recovery_linear_speed', -0.15).value
        self.recovery_angular_speed = self.declare_parameter(
            'recovery_angular_speed', 0.50
        ).value
        self.loop_patrol = self.declare_parameter('loop_patrol', True).value
        stop_at = self.declare_parameter('stop_at_waypoint', '').value
        flat_coords = self.declare_parameter('waypoints_flat', DEFAULT_WAYPOINTS_FLAT).value
        raw_names = self.declare_parameter('waypoint_names', DEFAULT_WAYPOINT_NAMES).value

        if not flat_coords or len(flat_coords) % 2 or not all(map(math.isfinite, flat_coords)):
            raise ValueError('waypoints_flat must contain complete, finite x/y pairs')
        self.waypoints: List[Tuple[float, float]] = [
            (float(flat_coords[i]), float(flat_coords[i + 1]))
            for i in range(0, len(flat_coords), 2)
        ]

        self.waypoint_names: List[str] = [
            raw_names[i] if i < len(raw_names) else f'WP{i}'
            for i in range(len(self.waypoints))
        ]
        if stop_at:
            if stop_at not in self.waypoint_names:
                raise ValueError(f'Unknown stop_at_waypoint: {stop_at}')
            end = self.waypoint_names.index(stop_at) + 1
            self.waypoints = self.waypoints[:end]
            self.waypoint_names = self.waypoint_names[:end]
            self.loop_patrol = False
        self.terminal_waypoint_pub = (
            self.create_publisher(Bool, '~/terminal_waypoint_reached', 10) if stop_at else None
        )

        self.current_wp_idx = 0
        self.lap_count = 0
        self.total_distance_m = 0.0
        self.skipped_waypoints = 0
        self.mission_completed = False
        self.visited_waypoints: Set[int] = set()

        self.robot_pose: Optional[Tuple[float, float, float]] = None
        self.last_odom_time = None
        self.progress_distance = None
        self.last_progress_time = self.get_clock().now()
        self.last_motion_pos = None
        self.last_motion_time = None

        self.recovery_until = self.get_clock().now()
        self.in_recovery = False
        self.recovery_attempts = 0
        self.recovery_turn_sign = 1.0
        self.reactive_state = 'UNKNOWN'

        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self._on_odom, qos_profile_sensor_data
        )
        self.state_sub = self.create_subscription(
            String, '/reactive_state', self._on_reactive_state, 10
        )
        self.cmd_pub = self.create_publisher(Twist, mission_cmd_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission_markers', 10)
        self.status_pub = self.create_publisher(String, mission_status_topic, 10)

        self.control_timer = self.create_timer(0.1, self._step_mission)
        self.marker_timer = self.create_timer(1.0, self._publish_markers)
        self.status_timer = self.create_timer(1.0, self._publish_status)
        self.get_logger().info(
            f'WarehouseMissionNode started with {len(self.waypoints)} patrol waypoints'
        )

    def _on_odom(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        if not all(map(math.isfinite, (pos.x, pos.y, yaw))):
            return

        now = self.get_clock().now()
        position = (pos.x, pos.y)
        if self.robot_pose is not None:
            step = math.dist(position, self.robot_pose[:2])
            if step <= 2.0:  # Ignore discontinuities such as a simulated teleport.
                self.total_distance_m += step
        if (self.last_motion_pos is None or
                math.dist(position, self.last_motion_pos) >= self.stuck_min_displacement):
            if self.last_motion_pos is not None:
                self.last_motion_time = now
            self.last_motion_pos = position
        self.robot_pose = (pos.x, pos.y, yaw)
        self.last_odom_time = now

    def _on_reactive_state(self, msg: String) -> None:
        self.reactive_state = msg.data

    def _advance_waypoint(self, reached: bool) -> None:
        """Count a loop only after visiting every zone and returning to the dock."""
        idx = self.current_wp_idx
        self.recovery_attempts = 0
        self.in_recovery = False
        self.progress_distance = None
        if self.loop_patrol and idx == 0:
            if reached and len(self.visited_waypoints) == len(self.waypoints):
                self.lap_count += 1
                self.get_logger().info(
                    f'Completed warehouse patrol lap #{self.lap_count} '
                    f'(total distance={self.total_distance_m:.1f}m)'
                )
            self.visited_waypoints.clear()

        if reached:
            self.visited_waypoints.add(idx)
        else:
            self.skipped_waypoints += 1

        if idx + 1 < len(self.waypoints):
            self.current_wp_idx += 1
        elif self.loop_patrol and len(self.waypoints) > 1:
            self.current_wp_idx = 0
        else:
            self.mission_completed = True
            if self.terminal_waypoint_pub is not None:
                self.terminal_waypoint_pub.publish(Bool(data=reached))
            if len(self.visited_waypoints) == len(self.waypoints):
                self.lap_count += 1
            self.get_logger().info(f'Patrol ended with {self.skipped_waypoints} skips')

    def _step_mission(self) -> None:
        now = self.get_clock().now()
        if self.last_odom_time is not None:
            age = (now - self.last_odom_time).nanoseconds * 1e-9
            if age < 0.0 or age > self.odom_timeout_sec:
                self.robot_pose = None
                self.last_odom_time = None
                self.progress_distance = None
                self.last_motion_pos = None
                self.last_motion_time = None
                self.in_recovery = False

        # Dev 3 falls back to cruise when the nominal command expires.
        if self.robot_pose is None or self.mission_completed:
            self.cmd_pub.publish(Twist())
            return

        rx, ry, ryaw = self.robot_pose
        gx, gy = self.waypoints[self.current_wp_idx]
        dist = math.hypot(gx - rx, gy - ry)
        label = self.waypoint_names[self.current_wp_idx]
        if dist <= self.goal_tolerance:
            self.get_logger().info(
                f'Reached {label} ({gx:.1f}, {gy:.1f}) | '
                f'lap={self.lap_count}, dist={self.total_distance_m:.1f}m'
            )
            self._advance_waypoint(reached=True)
            self.cmd_pub.publish(Twist())
            return

        if self.in_recovery and now >= self.recovery_until:
            self.in_recovery = False
            self.progress_distance = None

        # Circling an obstacle indefinitely must not keep resetting the watchdog.
        if (self.progress_distance is None or
                self.progress_distance - dist >= self.stuck_min_displacement):
            self.progress_distance = dist
            self.last_progress_time = now

        timeout = self.stuck_timeout_sec
        if (self.reactive_state in AVOIDING_STATES and self.last_motion_time is not None
                and self.last_motion_time > self.last_progress_time):
            timeout += self.avoid_stuck_grace_sec

        elapsed = (now - self.last_progress_time).nanoseconds * 1e-9
        if not self.in_recovery and elapsed >= timeout:
            if self.recovery_attempts >= self.max_recovery_attempts:
                self.get_logger().warning(
                    f'Skipping {label} after {self.recovery_attempts} recovery attempts'
                )
                self._advance_waypoint(reached=False)
                self.cmd_pub.publish(Twist())
                return

            self.recovery_attempts += 1
            self.recovery_turn_sign = recovery_turn_direction(self.recovery_attempts)
            self.recovery_until = now + Duration(seconds=self.recovery_duration_sec)
            self.in_recovery = True
            self.get_logger().warning(
                f'No progress toward {label} for {elapsed:.1f}s '
                f'(reactive={self.reactive_state}), recovery attempt '
                f'{self.recovery_attempts}/{self.max_recovery_attempts}'
            )

        if self.in_recovery:
            cmd = Twist()
            cmd.linear.x = self.recovery_linear_speed
            cmd.angular.z = self.recovery_angular_speed * self.recovery_turn_sign
            self.cmd_pub.publish(cmd)
            return

        desired_yaw = math.atan2(gy - ry, gx - rx)
        yaw_error = normalize_angle(desired_yaw - ryaw)

        cmd = Twist()
        cmd.angular.z = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, self.heading_kp * yaw_error),
        )
        alignment_factor = max(0.0, math.cos(yaw_error))
        approach_scale = compute_approach_speed_scale(
            dist, self.slowdown_distance, self.min_approach_speed_ratio
        )
        cmd.linear.x = self.patrol_speed * alignment_factor * approach_scale
        self.cmd_pub.publish(cmd)

    def _publish_status(self) -> None:
        label = self.waypoint_names[self.current_wp_idx]
        if self.mission_completed:
            mode = 'COMPLETED'
        elif self.robot_pose is None:
            mode = 'WAIT_ODOM'
        elif self.in_recovery:
            mode = f'RECOVERY({self.recovery_attempts}/{self.max_recovery_attempts})'
        else:
            mode = 'PATROL'

        dist_to_goal = 'unknown'
        if self.robot_pose is not None:
            distance = math.dist(self.waypoints[self.current_wp_idx], self.robot_pose[:2])
            dist_to_goal = f'{distance:.2f}m'

        status_msg = String()
        status_msg.data = (
            f'mode={mode} | target={label} ({self.current_wp_idx + 1}/{len(self.waypoints)}) '
            f'| dist_to_wp={dist_to_goal} | lap={self.lap_count} '
            f'| total_dist={self.total_distance_m:.1f}m | reactive={self.reactive_state} '
            f'| recovery_attempts={self.recovery_attempts}/{self.max_recovery_attempts} '
            f'| skipped={self.skipped_waypoints}'
        )
        self.status_pub.publish(status_msg)

    def _publish_markers(self) -> None:
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        for idx, (wx, wy) in enumerate(self.waypoints):
            cylinder = Marker()
            cylinder.header.frame_id = self.marker_frame_id
            cylinder.header.stamp = stamp
            cylinder.ns = 'warehouse_patrol'
            cylinder.id = idx
            cylinder.type = Marker.CYLINDER
            cylinder.action = Marker.ADD
            cylinder.pose.position.x = wx
            cylinder.pose.position.y = wy
            cylinder.pose.position.z = 0.2
            cylinder.pose.orientation.w = 1.0
            cylinder.scale.x = 0.45
            cylinder.scale.y = 0.45
            cylinder.scale.z = 0.4

            if not self.mission_completed and idx == self.current_wp_idx:
                # Green: active target waypoint
                cylinder.color.r = 0.1
                cylinder.color.g = 0.9
                cylinder.color.b = 0.2
                cylinder.color.a = 0.9
            elif idx in self.visited_waypoints:
                # Gray: already visited on current lap
                cylinder.color.r = 0.55
                cylinder.color.g = 0.55
                cylinder.color.b = 0.55
                cylinder.color.a = 0.7
            else:
                # Blue: upcoming unvisited waypoint
                cylinder.color.r = 0.2
                cylinder.color.g = 0.5
                cylinder.color.b = 0.95
                cylinder.color.a = 0.85

            marker_array.markers.append(cylinder)

            text_marker = Marker()
            text_marker.header.frame_id = self.marker_frame_id
            text_marker.header.stamp = stamp
            text_marker.ns = 'warehouse_patrol_labels'
            text_marker.id = idx
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.pose.position.x = wx
            text_marker.pose.position.y = wy
            text_marker.pose.position.z = 0.8
            text_marker.pose.orientation.w = 1.0
            text_marker.scale.z = 0.35
            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 0.95
            text_marker.text = self.waypoint_names[idx]
            marker_array.markers.append(text_marker)

        route_marker = Marker()
        route_marker.header.frame_id = self.marker_frame_id
        route_marker.header.stamp = stamp
        route_marker.ns = 'warehouse_patrol_route'
        route_marker.id = 0
        route_marker.type = Marker.LINE_STRIP
        route_marker.action = Marker.ADD
        route_marker.pose.orientation.w = 1.0
        route_marker.scale.x = 0.08
        route_marker.color.r = 1.0
        route_marker.color.g = 0.82
        route_marker.color.b = 0.12
        route_marker.color.a = 0.85

        if len(self.waypoints) > 1:
            route_marker.points = [Point(x=x, y=y, z=0.08) for x, y in self.waypoints]
            if self.loop_patrol:
                route_marker.points.append(route_marker.points[0])
            marker_array.markers.append(route_marker)
        self.marker_pub.publish(marker_array)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WarehouseMissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # SIGINT can invalidate the ROS context while the executor builds its wait set.
        if rclpy.ok():
            raise
    finally:
        try:
            if rclpy.ok():
                node.cmd_pub.publish(Twist())
            node.destroy_node()
        except KeyboardInterrupt:
            # A launch group can forward SIGINT again during node destruction.
            pass
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()

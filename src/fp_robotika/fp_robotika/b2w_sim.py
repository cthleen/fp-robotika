"""Run the Unitree B2-W policy in the warehouse and expose its ROS interfaces."""

import argparse
from contextlib import contextmanager, ExitStack
import ctypes
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import traceback
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .b2w_deck import DeckSurvey
from .b2w_stairs import (
    CLIMB_LEG_DAMPING,
    CLIMB_LEG_STIFFNESS,
    CLIMB_WHEEL_DAMPING,
    Stage,
    StairClimb,
)


LIDAR_HEIGHT = -0.15  # Below the chassis, relative to base_link.
LIDAR_FRAME = 'b2w_lidar'
MAX_LINEAR_SPEED = 0.60
MAX_TURN_LINEAR_SPEED = 0.30
MAX_ANGULAR_SPEED = 0.44
FLOOR_LEG_STIFFNESS = 350.0
FLOOR_LEG_DAMPING = 12.0
FLOOR_WHEEL_DAMPING = 8.5


def _approach(current, target, limit):
    return current + max(-limit, min(limit, target - current))


def _add_mesh_normals(mesh):
    # The sibling converter emits bare triangles. OGRE needs normals for lighting.
    lines = mesh.read_text(encoding='utf-8').splitlines(keepends=True)
    if any(line.startswith('vn ') for line in lines):
        return
    points = np.array([line.split()[1:] for line in lines if line.startswith('v ')], dtype=float)
    faces = np.array([line.split()[1:] for line in lines if line.startswith('f ')], dtype=int)
    faces -= 1
    a, b, c = (points[faces[:, column]] for column in range(3))
    face_normals = np.cross(b - a, c - a)
    normals = np.zeros_like(points)
    for column in range(3):
        np.add.at(normals, faces[:, column], face_normals)
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    normals /= np.where(lengths > 0.0, lengths, 1.0)
    with mesh.open('w', encoding='utf-8') as stream:
        stream.writelines(line for line in lines if not line.startswith('f '))
        np.savetxt(stream, normals, fmt='vn %.6f %.6f %.6f')
        indices = np.repeat(faces + 1, 2, axis=1)
        np.savetxt(stream, indices, fmt='f %d//%d %d//%d %d//%d')


def _add_lidar(world_path, climb_stairs):
    tree = ElementTree.parse(world_path)
    world = tree.find('world')
    # The external model converter appends its own world systems.
    plugins = set()
    for plugin in world.findall('plugin'):
        key = plugin.get('name')
        if key in plugins:
            world.remove(plugin)
        plugins.add(key)
    if 'gz::sim::systems::Sensors' not in plugins:
        plugin = ElementTree.SubElement(
            world, 'plugin', filename='gz-sim-sensors-system',
            name='gz::sim::systems::Sensors',
        )
        ElementTree.SubElement(plugin, 'render_engine').text = 'ogre2'

    model = world.find("model[@name='b2w_piper']")
    # The four driven wheels need lateral slip to turn in place.
    for tread in model.findall(".//collision[@name='tread']/surface/friction/ode"):
        tread.find('mu').text = '0.40' if climb_stairs else '0.14'
        ElementTree.SubElement(tread, 'fdir1').text = '0 0 1'  # Cylinder axis.
    # Keep the robot visible to Gazebo's camera and invisible to its own scan.
    for link in model.findall('link'):
        is_wheel = link.get('name').endswith('_foot')
        for visual in link.findall('visual'):
            ElementTree.SubElement(visual, 'visibility_flags').text = '1'
            uri = visual.findtext('geometry/mesh/uri')
            if uri is not None and uri.startswith('file:'):
                mesh = Path(unquote(urlparse(uri).path))
                if mesh.suffix == '.obj' and mesh.parent == world_path.parent:
                    _add_mesh_normals(mesh)
            material = ElementTree.SubElement(visual, 'material')
            ElementTree.SubElement(material, 'ambient').text = (
                '0.10 0.11 0.13 1' if is_wheel else '0.44 0.47 0.51 1'
            )
            ElementTree.SubElement(material, 'diffuse').text = (
                '0.16 0.17 0.20 1' if is_wheel else '0.62 0.66 0.71 1'
            )
    model.find("link[@name='base_link']").append(ElementTree.fromstring(f"""
      <sensor name="warehouse_lidar" type="gpu_lidar">
        <pose>0 0 {LIDAR_HEIGHT} 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>10</update_rate>
        <topic>/b2w/scan</topic>
        <gz_frame_id>{LIDAR_FRAME}</gz_frame_id>
        <lidar>
          <visibility_mask>2</visibility_mask>
          <scan>
            <horizontal>
              <samples>360</samples>
              <resolution>1</resolution>
              <min_angle>{-math.pi}</min_angle>
              <max_angle>{math.pi}</max_angle>
            </horizontal>
          </scan>
          <range><min>0.12</min><max>12.0</max><resolution>0.01</resolution></range>
        </lidar>
      </sensor>
    """))
    tree.write(world_path, encoding='utf-8', xml_declaration=True)


class B2wSimulation(Node):
    """Convert warehouse velocity commands to B2-W actions and publish odometry."""

    def __init__(self, actor, runner, args, motors):
        """Set up ROS topics and initialize the policy heading reference."""
        super().__init__('b2w_sim')
        self.actor = actor
        self.runner = runner
        self.args = args
        self.clock_pub = self.create_publisher(Clock, '/clock', 1)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_twist, 10)
        self.stairs = None
        self.deck = None
        self.stair_handoff = None
        if args.climb_stairs:
            self.stairs = StairClimb(actor, runner, self._report_stairs)
            self.stair_status = self.create_publisher(String, '/b2w/stair_status', 10)
            self.create_subscription(
                Bool, '/warehouse_mission_node/terminal_waypoint_reached',
                self._on_stair_handoff, 10,
            )
            self.action_scale = np.array([motor['scale'] for motor in motors.values()])
        if args.survey_mezzanine:
            self.deck = DeckSurvey(self._report_deck)
            self.deck_status = self.create_publisher(
                String, '/b2w/mezzanine_state',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self.create_subscription(Bool, '/b2w/mezzanine_ready', self._on_deck_ready, 10)
            self._report_deck('ground')
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        lidar = TransformStamped()
        lidar.header.frame_id = 'base_link'
        lidar.child_frame_id = LIDAR_FRAME
        lidar.transform.translation.z = LIDAR_HEIGHT
        lidar.transform.rotation.w = 1.0
        transforms = [lidar]
        if args.static_map_tf:
            map_tf = TransformStamped()
            map_tf.header.frame_id = 'map'
            map_tf.child_frame_id = 'odom'
            map_tf.transform.rotation.w = 1.0
            transforms.append(map_tf)
        self.static_tf.sendTransform(transforms)
        self.linear = 0.0
        self.angular = 0.0
        self.linear_target = 0.0
        self.angular_target = 0.0
        self.command_time = -math.inf
        self.heading = 0.0
        self.previous_time = 0.0

    def _on_stair_handoff(self, msg):
        self.stair_handoff = msg.data

    def _report_stairs(self, status):
        self.stair_status.publish(String(data=status))
        self.get_logger().info(f'Stair ascent: {status}')

    def _on_deck_ready(self, msg):
        self.deck.ready = msg.data

    def _report_deck(self, phase):
        self.deck_status.publish(String(data=phase))
        self.get_logger().info(f'Mezzanine: {phase}')

    def _on_twist(self, msg):
        if math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z):
            self.linear = max(-MAX_LINEAR_SPEED, min(MAX_LINEAR_SPEED, msg.linear.x))
            self.angular = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, msg.angular.z))
            self.command_time = time.monotonic()
        else:
            self.command_time = -math.inf

    def _publish_pose(self, state):
        clock = Clock()
        clock.clock = Time(nanoseconds=max(0, round(state.time * 1e9))).to_msg()
        self.clock_pub.publish(clock)
        odom = Odometry()
        odom.header.stamp = clock.clock if self.args.sim_time else self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        pos = odom.pose.pose.position
        pos.x = state.position[0] - self.args.spawn_x
        pos.y = state.position[1] - self.args.spawn_y
        pos.z = state.position[2]
        orientation = odom.pose.pose.orientation
        orientation.z = math.sin(state.yaw / 2)
        orientation.w = math.cos(state.yaw / 2)
        odom.twist.twist.linear.x = state.forward_velocity
        odom.twist.twist.angular.z = state.angular_velocity[2]
        self.odom_pub.publish(odom)
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = pos.x
        transform.transform.translation.y = pos.y
        transform.transform.translation.z = pos.z
        transform.transform.rotation = orientation
        self.tf.sendTransform(transform)

    def step(self, state):
        """Advance the control loop once with the latest Gazebo state."""
        rclpy.spin_once(self, timeout_sec=0)
        self._publish_pose(state)
        dt = state.time - self.previous_time
        self.previous_time = state.time
        if dt <= 0.0:
            self.heading = state.yaw
            self.command_time = -math.inf
            self.linear_target = 0.0
            self.angular_target = 0.0
            dt = 0.0
        fresh = state.time >= 2.0 and time.monotonic() - self.command_time < 0.5
        linear_command = self.linear if fresh else 0.0
        angular_command = self.angular if fresh else 0.0
        if self.stairs is not None and self.stair_handoff is not None:
            self.stairs.start(state, self.stair_handoff)
            self.stair_handoff = None
        if self.stairs is not None and self.stairs.stage != Stage.WAITING:
            commands = self.stairs.ground_commands(state)
            if self.deck is not None:
                deck_command = self.deck.update(state, self.stairs.stage)
                if deck_command is not None:
                    commands = deck_command
            if commands is None:
                if self.deck is not None and self.stairs.stage == Stage.COMPLETE:
                    self.heading = state.yaw
                    self.linear_target = 0.0
                    self.angular_target = 0.0
                return self.stairs.actions(state)
            linear_command, angular_command = commands
        turn_ratio = abs(angular_command) / MAX_ANGULAR_SPEED
        speed_limit = MAX_LINEAR_SPEED - turn_ratio * (MAX_LINEAR_SPEED - MAX_TURN_LINEAR_SPEED)
        linear_command = max(-speed_limit, min(speed_limit, linear_command))
        self.linear_target = _approach(self.linear_target, linear_command, 0.4 * dt)
        self.angular_target = _approach(
            self.angular_target, angular_command, 0.65 * dt,
        )
        linear = self.linear_target
        angular = self.angular_target
        if linear or angular:
            error = math.remainder(self.heading - state.yaw, math.tau)
            self.heading = state.yaw + max(-0.35, min(0.35, error + angular * dt))
        else:
            self.heading = state.yaw

        relative = self.runner.State.from_buffer_copy(state)
        heading_error = math.remainder(state.yaw - self.heading, math.tau)
        relative.yaw = heading_error
        prediction = self.actor.observe(relative, speed_target=abs(linear))
        targets = prediction.copy()
        targets[:self.runner.N_LEGS] *= 0.65
        action = self.runner.stabilize_on_flat_ground(
            relative, targets, abs(linear), self.actor.wheel_scale,
        )

        # Use the ONNX leg targets and wheel residual while tracking signed Twist commands.
        wheels = prediction[self.runner.N_LEGS:]
        residual = (0.2 * (wheels - wheels.mean())).clip(-0.10, 0.10)
        forward = linear + 0.6 * (linear - state.forward_velocity)
        forward_limit = MAX_LINEAR_SPEED if linear else 0.08
        forward = max(-forward_limit, min(forward_limit, forward)) if linear or angular else 0.0
        yaw_rate = angular - 1.5 * heading_error - 0.3 * (state.angular_velocity[2] - angular)
        yaw_rate = max(-MAX_ANGULAR_SPEED, min(MAX_ANGULAR_SPEED, yaw_rate))
        wheel_units = self.runner.WHEEL_TREAD_RADIUS * self.actor.wheel_scale
        blend_start = self.runner.FLAT_SETTLE_SECONDS
        blend = max(0.0, min(1.0, (state.time - blend_start) / self.runner.FLAT_BLEND_SECONDS))
        action[self.runner.N_LEGS:] = (
            (forward + self.runner.RIGHT_SIGN * (0.36 * yaw_rate)) / wheel_units
            + (residual if linear else 0.0)
        ) * blend
        self.actor.last_action = action
        return self._floor_motor_targets(state, action) if self.stairs is not None else action

    def _floor_motor_targets(self, state, action):
        # Preserve the floor controller's PD efforts with the native stair actuator gains.
        legs = slice(None, self.runner.N_LEGS)
        wheels = slice(self.runner.N_LEGS, None)
        position = (np.asarray(state.joint_position) - self.actor.rest) / self.action_scale
        velocity = np.asarray(state.joint_velocity) / self.action_scale
        targets = action.copy()
        targets[legs] = (
            position[legs] + (FLOOR_LEG_STIFFNESS / CLIMB_LEG_STIFFNESS)
            * (action[legs] - position[legs])
            + ((CLIMB_LEG_DAMPING - FLOOR_LEG_DAMPING) / CLIMB_LEG_STIFFNESS) * velocity[legs]
        )
        targets[wheels] = (
            velocity[wheels] + (FLOOR_WHEEL_DAMPING / CLIMB_WHEEL_DAMPING)
            * (action[wheels] - velocity[wheels])
        )
        return targets


@contextmanager
def _child(command):
    process = subprocess.Popen(command)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def _simulate(args, runner, node, env, motors):
    # The native controller and the ROS bridge share a Gazebo Transport partition.
    os.environ['GZ_PARTITION'] = f'fp-robotika-b2w-{os.getpid()}'
    library = ctypes.CDLL(str(args.workspace / '.gazebo-build/libb2w_gazebo.so'))
    run = library.run_b2w
    run.argtypes = [
        ctypes.c_char_p, ctypes.POINTER(runner.Actuator), ctypes.c_uint, ctypes.c_uint64,
        ctypes.c_bool, ctypes.c_bool, runner.Infer,
    ]
    run.restype = ctypes.c_int

    with tempfile.TemporaryDirectory(prefix='fp-robotika-b2w-') as directory, ExitStack() as stack:
        world, limits = runner.write_world(
            Path(directory), args.workspace / 'robot/b2w/b2w_piper.usda',
            env, motors, args.gui, args.world,
        )
        _add_lidar(world, args.climb_stairs)
        actuators = (runner.Actuator * len(motors))(*(
            runner.Actuator(
                name.encode(), motor['rest'], motor['scale'], motor['stiffness'],
                motor['damping'], motor['effort_limit_sim'], *limits[name],
            )
            for name, motor in motors.items()
        ))
        bridge = Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'
        processes = [stack.enter_context(_child([
            str(bridge), '/b2w/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '--ros-args', '-r', '/b2w/scan:=/scan',
            '-p', f'override_timestamps_with_wall_time:={str(not args.sim_time).lower()}',
        ]))]
        if args.gui:
            processes.append(stack.enter_context(_child(
                ['gz', 'sim', '-g', '-v', '1', '--render-engine-gui', 'ogre'],
            )))

        @runner.Infer
        def infer(state, output):
            if not rclpy.ok():
                return 1
            try:
                for process in processes:
                    if process.poll() is not None:
                        return 1 if process.returncode == 0 else -1
                action = node.step(state.contents)
                np.ctypeslib.as_array(output, shape=(len(action),))[:] = action
                return 0
            except Exception:
                if rclpy.ok():
                    traceback.print_exc()
                    return -1
                return 1

        # The rendered LiDAR replaces the external demo's gate-specific box scanner.
        return run(os.fsencode(world), actuators, env['decimation'], 0, args.gui, False, infer)


def main():
    """Load the external model and run the warehouse B2-W simulation."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', required=True, type=Path)
    parser.add_argument('--world', required=True, type=Path)
    parser.add_argument('--spawn-x', type=float, default=0.0)
    parser.add_argument('--spawn-y', type=float, default=0.0)
    parser.add_argument('--gui', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--sim-time', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--static-map-tf', action='store_true')
    parser.add_argument('--climb-stairs', action='store_true')
    parser.add_argument('--survey-mezzanine', action='store_true')
    args = parser.parse_args()
    if args.survey_mezzanine and not args.climb_stairs:
        parser.error('--survey-mezzanine requires --climb-stairs')

    # Optional dependency loaded only in the B2-W virtual environment.
    import run_policy as runner

    env = runner.load_environment(args.workspace / 'env.yaml')
    env['scene']['robot']['init_state']['pos'][:2] = [args.spawn_x, args.spawn_y]
    # Resolve wheel contacts at a smaller physics step without changing the policy rate.
    env['sim']['dt'] /= 2
    env['decimation'] *= 2
    motors = runner.policy_joints(env)
    for index, motor in enumerate(motors.values()):
        if index < runner.N_LEGS:
            motor.update(
                stiffness=CLIMB_LEG_STIFFNESS if args.climb_stairs else FLOOR_LEG_STIFFNESS,
                damping=CLIMB_LEG_DAMPING if args.climb_stairs else FLOOR_LEG_DAMPING,
            )
        else:
            motor['damping'] = CLIMB_WHEEL_DAMPING if args.climb_stairs else FLOOR_WHEEL_DAMPING
    # Keep the unmodified actor outputs so the integration can stabilize signed commands.
    actor = runner.Policy(env, motors, 0.0, True, args.workspace / 'policy.onnx')
    actor.lidar = None  # Flat-floor policy observations. /scan is for warehouse navigation.
    actor.next_report = math.inf  # The actor receives heading error rather than world yaw.
    rclpy.init(args=[])
    node = B2wSimulation(actor, runner, args, motors)
    try:
        return _simulate(args, runner, node, env, motors)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

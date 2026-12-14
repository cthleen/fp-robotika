"""Switch between ground and mezzanine SLAM or saved-map localization."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import SaveMap, SetInitialPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from .b2w_stairs import DECK_BASE_HEIGHT


DECK_HEIGHT = 2.40
GROUND_MAPPER = '/b2w_ground/slam_toolbox'
UPPER_MAPPER = '/b2w_mezzanine/slam_toolbox'
UPPER_MAP_SERVER = '/b2w_mezzanine/map_server'
UPPER_AMCL = '/b2w_mezzanine/amcl'
MAP_SAVER = '/b2w_map_saver'
MAP_TOPICS = {'ground': '/map_ground', 'mezzanine': '/map_mezzanine'}


class MezzanineMappingNode(Node):
    """Coordinate floor-specific scans, map publication, and the landing handoff."""

    def __init__(self):
        """Set up floor-specific inputs and the active map topic."""
        super().__init__('mezzanine_mapping')
        self.mode = self.declare_parameter('mode', 'map').value
        self.maps_dir = Path(self.declare_parameter('maps_dir', '.').value)
        self.phase = 'ground'
        self.height = None
        self.floor = 'ground'
        self.maps_seen = set()
        self.landing_pose = None
        self.localized = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.active_map = self.create_publisher(OccupancyGrid, '/map', latched)
        self.ready = self.create_publisher(Bool, '/b2w/mezzanine_ready', 10)
        self.scan_out = {
            floor: self.create_publisher(LaserScan, f'/b2w/{floor}_scan', qos_profile_sensor_data)
            for floor in MAP_TOPICS
        }
        self.create_subscription(
            String, '/b2w/mezzanine_state', self._receive_phase, latched,
        )
        self.create_subscription(Odometry, '/odom', self._receive_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._route_scan, qos_profile_sensor_data)
        self.create_subscription(
            OccupancyGrid, MAP_TOPICS['ground'], self._ground_map, latched,
        )
        self.create_subscription(
            OccupancyGrid, MAP_TOPICS['mezzanine'], self._upper_map, latched,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/b2w_mezzanine/pose', self._capture_landing_pose, 10,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/b2w_mezzanine/amcl_pose', self._mark_localized, 10,
        )

    def _receive_phase(self, msg):
        self.phase = msg.data

    def _receive_odom(self, msg):
        self.height = msg.pose.pose.position.z

    def _route_scan(self, scan):
        if self.height is None:
            return
        if self.phase == 'ground' and self.height < 1.0:
            self.scan_out['ground'].publish(scan)
        if (self.floor == 'mezzanine'
                and self.phase in ('landing', 'survey', 'parking', 'parked')
                and self.height >= DECK_BASE_HEIGHT):
            self.scan_out['mezzanine'].publish(scan)

    def _ground_map(self, msg):
        self._forward_map('ground', msg)

    def _upper_map(self, msg):
        self._forward_map('mezzanine', msg)

    def _forward_map(self, floor, msg):
        self.maps_seen.add(floor)
        if floor == self.floor:
            if floor == 'mezzanine':
                msg.info.origin.position.z = DECK_HEIGHT
            self.active_map.publish(msg)

    def _capture_landing_pose(self, msg):
        if self.phase == 'landing' and self.landing_pose is None:
            pose = msg.pose.pose
            self.landing_pose = {
                'x': pose.position.x, 'y': pose.position.y,
                'qz': pose.orientation.z, 'qw': pose.orientation.w,
            }

    def _mark_localized(self, _msg):
        self.localized = True

    def _wait(self, condition, label, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        while rclpy.ok() and not condition():
            if self.phase == 'failed':
                raise RuntimeError('The robot failed to reach or survey the upper deck')
            if deadline is not None and time.monotonic() >= deadline:
                raise RuntimeError(f'Timed out waiting for {label}')
            rclpy.spin_once(self, timeout_sec=0.1)
        if not rclpy.ok():
            raise ExternalShutdownException()

    def _call(self, service_type, name, request):
        client = self.create_client(service_type, name)
        try:
            self._wait(client.service_is_ready, name, timeout=30.0)
            future = client.call_async(request)
            self._wait(future.done, name, timeout=30.0)
            return future.result()
        finally:
            self.destroy_client(client)

    def _transition(self, node, transition_id):
        request = ChangeState.Request()
        request.transition.id = transition_id
        if not self._call(ChangeState, f'{node}/change_state', request).success:
            raise RuntimeError(f'Lifecycle transition {transition_id} failed for {node}')

    def _activate(self, node):
        self._transition(node, Transition.TRANSITION_CONFIGURE)
        self._transition(node, Transition.TRANSITION_ACTIVATE)

    def _save(self, floor):
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(prefix='.map-', dir=self.maps_dir) as temp:
            prefix = Path(temp) / floor
            request = SaveMap.Request(
                map_topic=MAP_TOPICS[floor], map_url=str(prefix),
                image_format='pgm', map_mode='trinary', free_thresh=0.25, occupied_thresh=0.65,
            )
            if not self._call(SaveMap, f'{MAP_SAVER}/save_map', request).result:
                raise RuntimeError(f'Could not save the {floor} map')
            if floor == 'mezzanine':
                anchor = prefix.with_suffix('.pose.json')
                anchor.write_text(json.dumps(self.landing_pose) + '\n', encoding='utf-8')
                anchor.replace(self.maps_dir / anchor.name)
            for suffix in ('.pgm', '.yaml'):
                source = prefix.with_suffix(suffix)
                source.replace(self.maps_dir / source.name)
        self.get_logger().info(f'Saved {floor} map to {self.maps_dir / (floor + ".yaml")}')

    def _start_localization(self):
        self._activate(UPPER_MAP_SERVER)
        self._activate(UPPER_AMCL)
        self._wait(lambda: 'mezzanine' in self.maps_seen, 'the saved mezzanine map', timeout=30.0)
        anchor = json.loads((self.maps_dir / 'mezzanine.pose.json').read_text(encoding='utf-8'))
        request = SetInitialPose.Request()
        msg = request.pose
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = anchor['x']
        msg.pose.pose.position.y = anchor['y']
        msg.pose.pose.orientation.z = anchor['qz']
        msg.pose.pose.orientation.w = anchor['qw']
        msg.pose.covariance[0] = msg.pose.covariance[7] = msg.pose.covariance[35] = 0.04
        self._call(SetInitialPose, '/b2w_mezzanine/set_initial_pose', request)
        self._wait(lambda: self.localized, 'AMCL pose on the upper deck', timeout=30.0)
        self.get_logger().info('AMCL localized on the mezzanine')

    def run(self):
        """Map the ground floor and hand off at the measured upper landing."""
        self._activate(GROUND_MAPPER)
        if self.mode == 'map':
            self._activate(MAP_SAVER)
        self._wait(lambda: self.phase != 'ground', 'Stair Foot')
        if self.mode == 'map':
            self._save('ground')
        self._transition(GROUND_MAPPER, Transition.TRANSITION_DEACTIVATE)
        self._wait(lambda: self.phase == 'landing', 'the landing')
        self.floor = 'mezzanine'
        if self.mode == 'map':
            self._activate(UPPER_MAPPER)
            self._wait(
                lambda: self.landing_pose is not None, 'the mezzanine SLAM pose', timeout=30.0,
            )
        else:
            self._start_localization()
        self.ready.publish(Bool(data=True))
        self._wait(lambda: self.phase == 'parked', 'the end of the mezzanine survey')
        if self.mode == 'map':
            self._save('mezzanine')
        self.get_logger().info('Mezzanine survey finished and robot parked')
        rclpy.spin(self)


def main():
    """Run the floor handoff until launch shuts down."""
    rclpy.init()
    node = MezzanineMappingNode()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, OSError, ValueError, KeyError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0

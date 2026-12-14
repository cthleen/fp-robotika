"""Unit tests for mission math helpers and static XML/SDF/YAML package assets."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from fp_robotika.warehouse_mission_node import (
    compute_approach_speed_scale,
    normalize_angle,
    recovery_turn_direction,
    yaw_from_quaternion,
)
import yaml

PKG_ROOT = Path(__file__).resolve().parent.parent


def test_yaw_from_quaternion_cardinal_angles():
    assert math.isclose(yaw_from_quaternion(0.0, 0.0, 0.0, 1.0), 0.0, abs_tol=1e-6)
    half_pi_q = math.sin(math.pi / 4.0)
    assert math.isclose(
        yaw_from_quaternion(0.0, 0.0, half_pi_q, half_pi_q),
        math.pi / 2.0,
        abs_tol=1e-6,
    )
    assert math.isclose(
        yaw_from_quaternion(0.0, 0.0, -half_pi_q, half_pi_q),
        -math.pi / 2.0,
        abs_tol=1e-6,
    )
    assert math.isclose(abs(yaw_from_quaternion(0.0, 0.0, 1.0, 0.0)), math.pi, abs_tol=1e-6)


def test_normalize_angle_wraps_to_pi():
    assert math.isclose(normalize_angle(0.0), 0.0, abs_tol=1e-6)
    assert math.isclose(normalize_angle(3.0 * math.pi), math.pi, abs_tol=1e-6) or math.isclose(
        normalize_angle(3.0 * math.pi), -math.pi, abs_tol=1e-6
    )
    assert math.isclose(normalize_angle(2.0 * math.pi + 0.35), 0.35, abs_tol=1e-6)
    assert math.isclose(normalize_angle(-2.0 * math.pi - 0.75), -0.75, abs_tol=1e-6)


def test_compute_approach_speed_scale_ramps_and_clamps():
    assert math.isclose(compute_approach_speed_scale(2.5, 1.5, 0.35), 1.0)
    assert math.isclose(compute_approach_speed_scale(0.75, 1.5, 0.35), 0.5)
    assert math.isclose(compute_approach_speed_scale(0.1, 1.5, 0.35), 0.35)
    assert math.isclose(compute_approach_speed_scale(0.2, 0.0, 0.35), 1.0)


def test_recovery_turn_direction_alternates():
    assert recovery_turn_direction(1) == 1.0
    assert recovery_turn_direction(2) == -1.0
    assert recovery_turn_direction(3) == 1.0
    assert recovery_turn_direction(4) == -1.0


def test_all_xml_and_sdf_assets_parse_cleanly():
    xml_files = [PKG_ROOT / 'package.xml']
    sdf_files = (
        sorted((PKG_ROOT / 'worlds').glob('*.sdf'))
        + sorted((PKG_ROOT / 'urdf').glob('*.sdf'))
        + sorted((PKG_ROOT / 'models').rglob('*.sdf'))
    )
    model_configs = sorted((PKG_ROOT / 'models').rglob('model.config'))

    assert len(sdf_files) >= 1
    assert len(model_configs) >= 1

    for xml_path in xml_files + model_configs:
        tree = ET.parse(xml_path)
        assert tree.getroot() is not None, f'Empty XML root in {xml_path}'

    for sdf_path in sdf_files:
        root = ET.parse(sdf_path).getroot()
        assert root.tag == 'sdf', f'Expected <sdf> root in {sdf_path}, got <{root.tag}>'
        version = root.attrib.get('version', '')
        assert version in {'1.6', '1.7', '1.8', '1.9', '1.10', '1.11'}, (
            f'Unexpected SDF version in {sdf_path}: {version!r}'
        )


def test_all_yaml_configs_parse_and_meet_contracts():
    config_files = sorted((PKG_ROOT / 'config').glob('*.yaml'))
    map_yaml_files = sorted((PKG_ROOT / 'maps').glob('*.yaml'))
    assert len(config_files) >= 5

    loaded = {}
    for yaml_path in config_files + map_yaml_files:
        with yaml_path.open('r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle)
        assert data is not None, f'YAML file is empty: {yaml_path}'
        loaded[yaml_path.name] = data

    # Mission waypoints contract
    mission_params = loaded['mission_waypoints.yaml']['warehouse_mission_node']['ros__parameters']
    waypoints_flat = mission_params['waypoints_flat']
    waypoint_names = mission_params['waypoint_names']
    assert len(waypoints_flat) >= 2 and len(waypoints_flat) % 2 == 0
    assert all(math.isfinite(float(val)) for val in waypoints_flat)
    assert len(waypoint_names) == len(waypoints_flat) // 2

    # Reactive thresholds ordering contract
    reactive_params = loaded['reactive_params.yaml']['reactive_avoider_node']['ros__parameters']
    assert reactive_params['front_stop_dist'] < reactive_params['front_slow_dist']
    assert reactive_params['front_slow_dist'] < reactive_params['front_clear_dist']

    # Gazebo bridge team contract topics
    bridge_topics = {entry['ros_topic_name'] for entry in loaded['gz_bridge.yaml']}
    required_topics = {'/clock', '/scan', '/odom', '/imu', '/tf', '/cmd_vel'}
    assert required_topics.issubset(bridge_topics), (
        f'Missing contract bridge topics: {required_topics - bridge_topics}'
    )

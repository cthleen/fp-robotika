"""Static launch description validation tests for fp_robotika."""

import importlib.util
from pathlib import Path

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument
import pytest

PKG_ROOT = Path(__file__).resolve().parent.parent


def _load_launch_module(filename: str):
    launch_path = PKG_ROOT / 'launch' / filename
    spec = importlib.util.spec_from_file_location(filename.replace('.', '_'), launch_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _declared_args(ld: LaunchDescription):
    return {
        entity.name: entity
        for entity in ld.entities
        if isinstance(entity, DeclareLaunchArgument)
    }


def test_slam_launch_description_declares_expected_arguments():
    module = _load_launch_module('slam.launch.py')
    ld = module.generate_launch_description()
    assert isinstance(ld, LaunchDescription)
    args = _declared_args(ld)
    assert {'use_sim_time', 'slam_params_file'}.issubset(args.keys())


def test_warehouse_bringup_launch_declares_all_arguments():
    module = _load_launch_module('warehouse_bringup.launch.py')
    ld = module.generate_launch_description()
    assert isinstance(ld, LaunchDescription)
    args = _declared_args(ld)
    required_args = {
        'robot_mode',
        'b2w_workspace',
        'b2w_gui',
        'b2w_climb_stairs',
        'b2w_mezzanine',
        'b2w_maps_dir',
        'world',
        'use_sim_time',
        'enable_reactive',
        'enable_mission',
        'enable_slam',
        'enable_nav2',
        'nav2_params_file',
        'map',
        'rviz',
        'startup_delay_sec',
        'spawn_x',
        'spawn_y',
        'command_interface',
        'disable_camera',
        'disable_d455',
        'disable_velodyne_lidar',
    }
    assert required_args.issubset(args.keys())
    context = LaunchContext()
    assert args['robot_mode'].default_value[0].perform(context) == 'go2'
    assert args['enable_nav2'].default_value[0].perform(context) == 'false'
    assert args['b2w_mezzanine'].default_value[0].perform(context) == 'off'


def test_mezzanine_mapping_requires_b2w_stair_mission():
    module = _load_launch_module('warehouse_bringup.launch.py')
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations['robot_mode'] = 'fallback'
    context.launch_configurations['b2w_mezzanine'] = 'map'

    with pytest.raises(RuntimeError, match='requires the B2-W stair mission'):
        module._build_runtime_actions(context)


def test_b2w_mode_reports_missing_policy_workspace(tmp_path):
    module = _load_launch_module('warehouse_bringup.launch.py')
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations['robot_mode'] = 'b2w'
    context.launch_configurations['b2w_workspace'] = str(tmp_path)

    with pytest.raises(RuntimeError, match='Missing B2-W files:.*policy.onnx'):
        module._build_runtime_actions(context)


def test_nav2_without_slam_raises_when_map_missing(tmp_path):
    module = _load_launch_module('warehouse_bringup.launch.py')
    ld = module.generate_launch_description()
    context = LaunchContext()
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    context.launch_configurations['robot_mode'] = 'fallback'
    context.launch_configurations['enable_slam'] = 'false'
    context.launch_configurations['enable_nav2'] = 'true'
    context.launch_configurations['map'] = str(tmp_path / 'nonexistent_map.yaml')

    with pytest.raises(RuntimeError, match='Nav2 map file not found'):
        module._build_runtime_actions(context)

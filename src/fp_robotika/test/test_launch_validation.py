"""Static launch description validation tests for fp_robotika."""

import importlib.util
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument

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


def test_warehouse_bringup_launch_declares_core_arguments():
    module = _load_launch_module('warehouse_bringup.launch.py')
    ld = module.generate_launch_description()
    assert isinstance(ld, LaunchDescription)
    args = _declared_args(ld)
    required_args = {
        'robot_mode',
        'world',
        'use_sim_time',
        'enable_reactive',
        'enable_mission',
        'enable_slam',
        'rviz',
        'command_interface',
        'disable_d455',
        'disable_velodyne_lidar',
    }
    assert required_args.issubset(args.keys())

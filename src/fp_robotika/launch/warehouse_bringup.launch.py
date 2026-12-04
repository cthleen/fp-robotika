"""Master one-command bring-up launch file for FP Robotika warehouse simulation."""

import os

from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_simulation_actions(context, *args, **kwargs):
    pkg_fp = get_package_share_directory('fp_robotika')
    robot_mode = LaunchConfiguration('robot_mode').perform(context).strip().lower()
    world_path = LaunchConfiguration('world').perform(context)
    disable_d455 = LaunchConfiguration('disable_d455').perform(context)
    disable_velodyne = LaunchConfiguration('disable_velodyne_lidar').perform(context)
    command_interface = LaunchConfiguration('command_interface').perform(context)

    actions = []

    if robot_mode == 'go2':
        try:
            pkg_go2_sim = get_package_share_directory('unitree_go2_sim')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "Package 'unitree_go2_sim' was not found. "
                'Import external dependencies first with: '
                'vcs import src < dependencies.repos && colcon build --symlink-install, '
                'or launch with robot_mode:=fallback for the built-in Gazebo scout robot.'
            ) from exc

        actions.append(
            LogInfo(msg=f'[fp_robotika] Launching Unitree Go2 (CHAMP) in world: {world_path}')
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_go2_sim, 'launch', 'unitree_go2_launch.py')
                ),
                launch_arguments={
                    'world': world_path,
                    'rviz': 'false',
                    'command_interface': command_interface,
                    'disable_d455': disable_d455,
                    'disable_velodyne_lidar': disable_velodyne,
                }.items(),
            )
        )
        return actions

    # Self-contained Gazebo Harmonic fallback mode (zero external robot repos required)
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    fallback_sdf = os.path.join(pkg_fp, 'urdf', 'warehouse_scout_fallback.sdf')
    bridge_cfg = os.path.join(pkg_fp, 'config', 'gz_bridge.yaml')

    actions.append(
        LogInfo(msg=f'[fp_robotika] Launching fallback scout robot in world: {world_path}')
    )
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {world_path}'}.items(),
        )
    )
    actions.append(
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-file', fallback_sdf, '-name', 'warehouse_scout'],
            output='screen',
        )
    )
    actions.append(
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
            output='screen',
        )
    )
    return actions


def generate_launch_description() -> LaunchDescription:
    pkg_fp = get_package_share_directory('fp_robotika')

    default_world = os.path.join(pkg_fp, 'worlds', 'warehouse_mezzanine.sdf')
    reactive_params = os.path.join(pkg_fp, 'config', 'reactive_params.yaml')
    mission_params = os.path.join(pkg_fp, 'config', 'mission_waypoints.yaml')
    rviz_config = os.path.join(pkg_fp, 'rviz', 'warehouse.rviz')
    models_path = os.path.join(pkg_fp, 'models')

    enable_reactive = LaunchConfiguration('enable_reactive')
    enable_mission = LaunchConfiguration('enable_mission')
    enable_slam = LaunchConfiguration('enable_slam')
    rviz_flag = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_mode',
            default_value='go2',
            description='Robot backend: "go2" (unitree_go2_ros2 CHAMP) or "fallback" (built-in scout)',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Path to custom Gazebo Harmonic .sdf world file',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'enable_reactive',
            default_value='true',
            description='Launch reactive obstacle avoidance node',
        ),
        DeclareLaunchArgument(
            'enable_mission',
            default_value='true',
            description='Launch warehouse waypoint patrol node',
        ),
        DeclareLaunchArgument(
            'enable_slam',
            default_value='true',
            description='Launch SLAM Toolbox online async mapping',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz2 visualization',
        ),
        DeclareLaunchArgument(
            'command_interface',
            default_value='effort',
            description='Go2 ros2_control command interface (effort or position)',
        ),
        DeclareLaunchArgument(
            'disable_d455',
            default_value='true',
            description='Disable Go2 D455 depth camera to reduce CPU load',
        ),
        DeclareLaunchArgument(
            'disable_velodyne_lidar',
            default_value='true',
            description='Disable Go2 Velodyne 3D LiDAR to reduce CPU load',
        ),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=models_path + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ),
        OpaqueFunction(function=_build_simulation_actions),
        Node(
            package='fp_robotika',
            executable='reactive_avoider_node',
            name='reactive_avoider_node',
            parameters=[reactive_params, {'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(enable_reactive),
        ),
        Node(
            package='fp_robotika',
            executable='warehouse_mission_node',
            name='warehouse_mission_node',
            parameters=[mission_params, {'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(enable_mission),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_fp, 'launch', 'slam.launch.py')
            ),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
            condition=IfCondition(enable_slam),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
            condition=IfCondition(rviz_flag),
        ),
    ])

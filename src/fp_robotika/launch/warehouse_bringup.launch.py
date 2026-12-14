"""Master one-command bring-up launch file for FP Robotika warehouse simulation."""

import importlib.util
import os
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
import yaml


def _as_bool(value: str) -> bool:
    return value.strip().lower() in {'1', 'true', 'yes', 'on'}


def _on_b2w_exit(_event, context):
    if not context.is_shutdown:
        return [Shutdown(reason='B2-W simulator exited')]
    return []


def _has_warehouse_stairs(world):
    models = {
        include.findtext('uri')
        for include in ElementTree.parse(world).findall('world/include')
        if include.find('pose') is None
    }
    return {'model://warehouse_mezzanine_stairs', 'model://warehouse_arch_mezzanine'} <= models


def _b2w_actions(
    context, world, spawn_x, spawn_y, use_sim_time, static_map_tf, climb_stairs, mezzanine_mode,
):
    override = LaunchConfiguration('b2w_workspace').perform(context)
    if override:
        workspace = Path(override).expanduser().resolve()
    else:
        workspace = Path(get_package_share_directory('fp_robotika_b2w'))
    python = workspace / '.gazebo-venv/bin/python'
    required = [
        python, workspace / '.gazebo-build/libb2w_gazebo.so', workspace / 'gazebo/run_policy.py',
        workspace / 'env.yaml', workspace / 'policy.onnx', workspace / 'robot/b2w/b2w_piper.usda',
    ]
    missing = [str(path) for path in required if not path.is_file()]
    if missing:
        raise RuntimeError(
            'Missing B2-W files: ' + ', '.join(missing) +
            '. Build the bundled fp_robotika_b2w package, or prepare the external workspace '
            'selected by b2w_workspace.'
        )
    gui = _as_bool(LaunchConfiguration('b2w_gui').perform(context))
    command = [
        str(python), '-u', '-m', 'fp_robotika.b2w_sim',
        '--workspace', str(workspace), '--world', world,
        '--spawn-x', spawn_x, '--spawn-y', spawn_y,
        '--gui' if gui else '--no-gui',
        '--sim-time' if use_sim_time else '--no-sim-time',
    ]
    if static_map_tf:
        command.append('--static-map-tf')
    if climb_stairs:
        command.append('--climb-stairs')
    if mezzanine_mode != 'off':
        command.append('--survey-mezzanine')
    python_path = [str(workspace / 'gazebo'), os.pathsep, os.environ.get('PYTHONPATH', '')]
    simulator = ExecuteProcess(
        cmd=command, additional_env={'PYTHONPATH': python_path}, output='screen',
    )
    return [
        LogInfo(msg=f'[fp_robotika] Launching Unitree B2-W at ({spawn_x}, {spawn_y}) in {world}'),
        RegisterEventHandler(OnProcessExit(
            target_action=simulator, on_exit=_on_b2w_exit,
        )),
        simulator,
    ]


def _mezzanine_actions(pkg_fp, mode, maps_dir, use_sim_time):
    required = ('nav2_map_server', 'nav2_amcl') if mode == 'localize' else ('nav2_map_server',)
    for package in required:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError as exc:
            apt_package = package.replace('_', '-')
            raise RuntimeError(
                f'B2-W mezzanine mode requires {package}. Source your Nav2 overlay in this '
                f'terminal, or install it with sudo apt install ros-jazzy-{apt_package}.'
            ) from exc
    if mode == 'localize':
        for filename in ('mezzanine.yaml', 'mezzanine.pgm', 'mezzanine.pose.json'):
            if not (maps_dir / filename).is_file():
                raise RuntimeError(
                    f'Missing mezzanine map file {maps_dir / filename}. '
                    'Run b2w_mezzanine:=map first with the same b2w_maps_dir.'
                )

    with open(os.path.join(pkg_fp, 'config', 'slam_params.yaml'), encoding='utf-8') as stream:
        params = yaml.safe_load(stream)['slam_toolbox']['ros__parameters']

    def mapper(floor, scan):
        return LifecycleNode(
            package='slam_toolbox', executable='async_slam_toolbox_node',
            name='slam_toolbox', namespace=f'b2w_{floor}', output='screen',
            parameters=[{
                **params, 'use_sim_time': use_sim_time, 'use_map_saver': False,
                'use_lifecycle_manager': False, 'scan_topic': scan,
            }],
            remappings=[('/map', f'/map_{floor}'), ('/map_metadata', f'/map_{floor}_metadata')],
        )

    actions = [mapper('ground', '/b2w/ground_scan')]
    if mode == 'map':
        actions.extend([
            mapper('mezzanine', '/b2w/mezzanine_scan'),
            LifecycleNode(
                package='nav2_map_server', executable='map_saver_server',
                name='b2w_map_saver', namespace='', output='screen',
                parameters=[{'use_sim_time': use_sim_time, 'save_map_timeout': 8.0}],
            ),
        ])
    else:
        actions.extend([
            LifecycleNode(
                package='nav2_map_server', executable='map_server',
                name='map_server', namespace='b2w_mezzanine', output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'yaml_filename': str(maps_dir / 'mezzanine.yaml'),
                    'topic_name': '/map_mezzanine', 'frame_id': 'map',
                }],
            ),
            LifecycleNode(
                package='nav2_amcl', executable='amcl', name='amcl',
                namespace='b2w_mezzanine', output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time, 'global_frame_id': 'map',
                    'odom_frame_id': 'odom', 'base_frame_id': 'base_link',
                    'scan_topic': '/b2w/mezzanine_scan', 'map_topic': '/map_mezzanine',
                    'laser_max_range': 12.0,
                }],
            ),
        ])
    actions.append(Node(
        package='fp_robotika', executable='mezzanine_mapping_node', output='screen',
        parameters=[{'mode': mode, 'maps_dir': str(maps_dir), 'use_sim_time': use_sim_time}],
    ))
    return actions


def _load_go2_launch_actions(
    pkg_go2_sim: str,
    launch_arguments: dict,
    suppress_static_map_tf: bool,
):
    """Load unitree_go2_launch.py, optionally filtering its static map->odom TF."""
    launch_file = os.path.join(pkg_go2_sim, 'launch', 'unitree_go2_launch.py')
    if not suppress_static_map_tf:
        return [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file),
                launch_arguments=launch_arguments.items(),
            )
        ]

    spec = importlib.util.spec_from_file_location('unitree_go2_launch_upstream', launch_file)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'Unable to load upstream launch file: {launch_file}')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    upstream_ld = module.generate_launch_description()

    filtered_entities = []
    suppressed = False
    for entity in upstream_ld.entities:
        # Suppress upstream static map->odom TF when SLAM or Nav2 AMCL owns map->odom.
        if (
            isinstance(entity, Node)
            and getattr(entity, '_Node__node_name', None) == 'map_to_odom_tf_node'
        ):
            suppressed = True
            continue
        filtered_entities.append(entity)

    scoped_actions = [
        SetLaunchConfiguration(name=key, value=val)
        for key, val in launch_arguments.items()
    ]
    scoped_actions.extend(filtered_entities)

    actions = []
    if suppressed:
        actions.append(
            LogInfo(
                msg=(
                    '[fp_robotika] Suppressed upstream static map->odom TF '
                    '(map->odom owned by SLAM/Nav2).'
                )
            )
        )
    actions.append(GroupAction(actions=scoped_actions, scoped=True))
    return actions


def _build_runtime_actions(context, *args, **kwargs):
    pkg_fp = get_package_share_directory('fp_robotika')
    robot_mode = LaunchConfiguration('robot_mode').perform(context).strip().lower()
    world_path = LaunchConfiguration('world').perform(context)
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context)
    use_sim_time = _as_bool(use_sim_time_str)
    enable_reactive = _as_bool(LaunchConfiguration('enable_reactive').perform(context))
    enable_mission = _as_bool(LaunchConfiguration('enable_mission').perform(context))
    enable_slam = _as_bool(LaunchConfiguration('enable_slam').perform(context))
    enable_nav2 = _as_bool(LaunchConfiguration('enable_nav2').perform(context))
    mezzanine_mode = LaunchConfiguration('b2w_mezzanine').perform(context).strip().lower()
    if mezzanine_mode not in {'off', 'map', 'localize'}:
        raise RuntimeError('b2w_mezzanine expects off, map, or localize.')
    nav2_params_file = LaunchConfiguration('nav2_params_file').perform(context)
    map_yaml = LaunchConfiguration('map').perform(context)
    disable_camera = LaunchConfiguration('disable_camera').perform(context)
    disable_d455 = LaunchConfiguration('disable_d455').perform(context)
    disable_velodyne = LaunchConfiguration('disable_velodyne_lidar').perform(context)
    command_interface = LaunchConfiguration('command_interface').perform(context)
    spawn_x = LaunchConfiguration('spawn_x').perform(context).strip() or '0.0'
    spawn_y = LaunchConfiguration('spawn_y').perform(context).strip() or '0.0'
    delay_raw = LaunchConfiguration('startup_delay_sec').perform(context).strip()

    if robot_mode not in {'go2', 'b2w', 'fallback'}:
        raise RuntimeError(
            f"Unsupported robot_mode '{robot_mode}'. Expected 'go2', 'b2w' or 'fallback'."
        )

    if delay_raw:
        try:
            startup_delay = max(0.0, float(delay_raw))
        except ValueError as exc:
            raise RuntimeError(
                f"Invalid startup_delay_sec '{delay_raw}': expected a non-negative float."
            ) from exc
    else:
        # Go2 joint_group_effort_controller spawner runs at 30 s; allow time to stand.
        startup_delay = {'go2': 35.0, 'b2w': 6.0, 'fallback': 4.0}[robot_mode]

    actions = []

    climb_stairs = (
        robot_mode == 'b2w' and enable_mission and not enable_nav2
        and _as_bool(LaunchConfiguration('b2w_climb_stairs').perform(context))
        and _has_warehouse_stairs(world_path)
    )
    if mezzanine_mode != 'off':
        if not (climb_stairs and enable_slam and enable_reactive):
            raise RuntimeError(
                'b2w_mezzanine requires the B2-W stair mission, reactive avoidance, and SLAM.'
            )
        maps_path = LaunchConfiguration('b2w_maps_dir').perform(context)
        maps_dir = Path(maps_path).expanduser().resolve()
        actions.extend(_mezzanine_actions(pkg_fp, mezzanine_mode, maps_dir, use_sim_time))
    elif enable_slam:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_fp, 'launch', 'slam.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time_str}.items(),
        ))
    if robot_mode == 'go2':
        try:
            pkg_go2_sim = get_package_share_directory('unitree_go2_sim')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "Package 'unitree_go2_sim' was not found. "
                'Import external dependencies first with: '
                'vcs import src < dependencies-go2.repos && colcon build --symlink-install, '
                'or launch with robot_mode:=fallback for the built-in Gazebo scout robot.'
            ) from exc

        actions.append(
            LogInfo(
                msg=(
                    f'[fp_robotika] Launching Unitree Go2 (CHAMP, {command_interface}) '
                    f'at ({spawn_x}, {spawn_y}) in world: {world_path}'
                )
            )
        )
        go2_args = {
            'world': world_path,
            'rviz': 'false',
            'use_sim_time': use_sim_time_str,
            'world_init_x': spawn_x,
            'world_init_y': spawn_y,
            'command_interface': command_interface,
            'disable_camera': disable_camera,
            'disable_d455': disable_d455,
            'disable_velodyne_lidar': disable_velodyne,
        }
        actions.extend(
            _load_go2_launch_actions(
                pkg_go2_sim=pkg_go2_sim,
                launch_arguments=go2_args,
                suppress_static_map_tf=(enable_slam or enable_nav2),
            )
        )
        # Convert Unitree 4D LiDAR PointCloud2 (/unitree_lidar/points) to 2D /scan.
        actions.append(
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name='pointcloud_to_laserscan',
                remappings=[
                    ('cloud_in', '/unitree_lidar/points'),
                    ('scan', '/scan'),
                ],
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'target_frame': 'base_link',
                    'transform_tolerance': 0.1,
                    'min_height': -0.08,
                    'max_height': 0.35,
                    'angle_min': -3.14159,
                    'angle_max': 3.14159,
                    'angle_increment': 0.0174533,
                    'scan_time': 0.1,
                    'range_min': 0.20,
                    'range_max': 12.0,
                    'use_inf': True,
                    'inf_epsilon': 1.0,
                }],
                output='screen',
            )
        )
    elif robot_mode == 'b2w':
        actions.extend(_b2w_actions(
            context, world_path, spawn_x, spawn_y, use_sim_time, not (enable_slam or enable_nav2),
            climb_stairs, mezzanine_mode,
        ))
    else:
        pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
        fallback_sdf = os.path.join(pkg_fp, 'urdf', 'warehouse_scout_fallback.sdf')
        bridge_cfg = os.path.join(pkg_fp, 'config', 'gz_bridge.yaml')

        actions.append(
            LogInfo(
                msg=(
                    f'[fp_robotika] Launching fallback scout robot '
                    f'at ({spawn_x}, {spawn_y}) in world: {world_path}'
                )
            )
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
                arguments=[
                    '-file', fallback_sdf,
                    '-name', 'warehouse_scout',
                    '-x', spawn_x,
                    '-y', spawn_y,
                ],
                output='screen',
            )
        )
        actions.append(
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                parameters=[{'config_file': bridge_cfg, 'use_sim_time': use_sim_time}],
                output='screen',
            )
        )

    # Delayed startup for autonomy nodes so Gazebo & CHAMP controllers stabilize first.
    reactive_params = os.path.join(pkg_fp, 'config', 'reactive_params.yaml')
    mission_params = os.path.join(pkg_fp, 'config', 'mission_waypoints.yaml')
    robot_params = (
        [os.path.join(pkg_fp, 'config', 'b2w_patrol.yaml')] if robot_mode == 'b2w' else []
    )
    delayed_nodes = []
    if enable_reactive:
        delayed_nodes.append(
            Node(
                package='fp_robotika',
                executable='reactive_avoider_node',
                name='reactive_avoider_node',
                parameters=[reactive_params, *robot_params, {'use_sim_time': use_sim_time}],
                output='screen',
            )
        )
    if enable_mission:
        mission_overrides = {'use_sim_time': use_sim_time}
        if climb_stairs:
            mission_overrides['stop_at_waypoint'] = 'WP8: Stair Foot'
        delayed_nodes.append(
            Node(
                package='fp_robotika',
                executable='warehouse_mission_node',
                name='warehouse_mission_node',
                parameters=[mission_params, *robot_params, mission_overrides],
                output='screen',
            )
        )
    if delayed_nodes:
        actions.append(
            LogInfo(
                msg=(
                    f'[fp_robotika] Scheduling autonomy nodes after '
                    f'{startup_delay:.1f}s startup delay.'
                )
            )
        )
        actions.append(TimerAction(period=startup_delay, actions=delayed_nodes))

    # Optional Nav2 integration (online SLAM+Nav2 or saved-map localization+Nav2).
    if enable_nav2:
        if enable_reactive:
            actions.append(
                LogInfo(
                    msg=(
                        '[fp_robotika] WARNING: both enable_nav2 and enable_reactive '
                        'are true; both publish to /cmd_vel. Set enable_reactive:=false '
                        'when driving exclusively with Nav2.'
                    )
                )
            )
        if not enable_slam and not os.path.isfile(map_yaml):
            raise RuntimeError(
                f"Nav2 map file not found: '{map_yaml}'. "
                'Save a SLAM map first with `ros2 run nav2_map_server map_saver_cli '
                '-f src/fp_robotika/maps/warehouse_map`, or pass enable_slam:=true.'
            )
        try:
            pkg_nav2 = get_package_share_directory('nav2_bringup')
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "Package 'nav2_bringup' was not found. Install ros-jazzy-nav2-bringup."
            ) from exc

        if robot_mode == 'b2w' and nav2_params_file == os.path.join(
            pkg_fp, 'config', 'nav2_params.yaml',
        ):
            from nav2_common.launch import RewrittenYaml
            nav2_params_file = RewrittenYaml(
                source_file=nav2_params_file,
                param_rewrites={'robot_radius': '0.70', 'inflation_radius': '0.85'},
                convert_types=True,
            )

        if enable_slam:
            nav2_launch = os.path.join(pkg_nav2, 'launch', 'navigation_launch.py')
            nav2_args = {
                'use_sim_time': use_sim_time_str,
                'params_file': nav2_params_file,
            }
        else:
            nav2_launch = os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')
            nav2_args = {
                'map': map_yaml,
                'use_sim_time': use_sim_time_str,
                'params_file': nav2_params_file,
            }

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments=nav2_args.items(),
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    pkg_fp = get_package_share_directory('fp_robotika')

    default_world = os.path.join(pkg_fp, 'worlds', 'warehouse_mezzanine.sdf')
    default_nav2_params = os.path.join(pkg_fp, 'config', 'nav2_params.yaml')
    default_map = os.path.join(pkg_fp, 'maps', 'warehouse_map.yaml')
    rviz_config = os.path.join(pkg_fp, 'rviz', 'warehouse.rviz')
    models_path = os.path.join(pkg_fp, 'models')

    rviz_flag = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_mode',
            default_value='b2w',
            description=(
                'Robot backend: "go2" (unitree_go2_ros2 CHAMP), '
                '"b2w" (Unitree B2-W ONNX) or "fallback" (built-in scout)'
            ),
        ),
        DeclareLaunchArgument(
            'b2w_workspace',
            default_value=EnvironmentVariable('B2W_WORKSPACE', default_value=''),
            description='Optional external B2-W workspace. Defaults to the installed model.',
        ),
        DeclareLaunchArgument(
            'b2w_gui',
            default_value='true',
            description='Open the Gazebo GUI for B2-W mode',
        ),
        DeclareLaunchArgument(
            'b2w_climb_stairs',
            default_value='true',
            description='End the B2-W mission with an ascent to the warehouse mezzanine',
        ),
        DeclareLaunchArgument(
            'b2w_mezzanine',
            default_value='off',
            description='Upper deck survey with new maps (map) or saved-map AMCL (localize)',
        ),
        DeclareLaunchArgument(
            'b2w_maps_dir',
            default_value='maps/b2w',
            description='Directory for generated B2-W floor maps and landing pose',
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
            'enable_nav2',
            default_value='false',
            description='Launch Nav2 stack (navigation_launch with SLAM, or bringup with map)',
        ),
        DeclareLaunchArgument(
            'nav2_params_file',
            default_value=default_nav2_params,
            description='Path to Nav2 YAML parameter file',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Path to saved SLAM map YAML for Nav2 localization mode',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz2 visualization',
        ),
        DeclareLaunchArgument(
            'startup_delay_sec',
            default_value='',
            description=(
                'Delay (seconds) before starting reactive & mission nodes '
                '(default: 35.0 for go2, 6.0 for b2w, 4.0 for fallback)'
            ),
        ),
        DeclareLaunchArgument(
            'spawn_x',
            default_value='0.0',
            description='Initial robot X coordinate in world frame (meters)',
        ),
        DeclareLaunchArgument(
            'spawn_y',
            default_value='0.0',
            description='Initial robot Y coordinate in world frame (meters)',
        ),
        DeclareLaunchArgument(
            'command_interface',
            default_value='effort',
            description='Go2 ros2_control command interface (effort or position)',
        ),
        DeclareLaunchArgument(
            'disable_camera',
            default_value='true',
            description='Disable Go2 front mono camera to reduce CPU load',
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
        OpaqueFunction(function=_build_runtime_actions),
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

"""Navigation stack for the floor-plan experiments, in one of three modes.

Start Gazebo first (same as for slam_nav.launch.py), then:

    ros2 launch pathsense_description nav_experiment.launch.py mode:=slam
    ros2 launch pathsense_description nav_experiment.launch.py mode:=prior  prior_map:=<share>/maps/ground_prior.yaml
    ros2 launch pathsense_description nav_experiment.launch.py mode:=hybrid prior_map:=<share>/maps/ground_prior.yaml

mode:=slam    SLAM Toolbox maps from scratch; Nav2 plans on the growing SLAM map (/map).
              Nothing is known in advance (baseline).
mode:=prior   The floor-plan map is loaded by map_server and AMCL localises in it. Nav2
              plans on the plan from the first second. Obstacles the plan does not show
              are only in the costmaps' obstacle layers.
mode:=hybrid  SLAM Toolbox maps live AND map_fusion_node merges its map into the plan:
              Nav2 plans on /fused_map (plan where unseen, SLAM where seen). The fused
              map is saved as a new version at shutdown (save_dir), so the next run can
              start from it (prior_map:=<save_dir>/<name>_vN.yaml).

Then drive with graph_navigator.py (or benchmark_runner.py), using --localizer amcl for
mode:=prior and --localizer slam otherwise.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = get_package_share_directory('pathsense_description')


def nav2_params(mode, base_file, map_topic):
    """Rewrite the SLAM-mode Nav2 parameters for the chosen mode; returns a temp file path."""
    p = yaml.safe_load(open(base_file))
    gc = p['global_costmap']['global_costmap']['ros__parameters']
    if mode in ('prior', 'hybrid'):
        # the whole floor is known from the plan: a fixed costmap the size of the map
        gc['rolling_window'] = False
        gc.pop('width', None)
        gc.pop('height', None)
    gc['static_layer']['map_topic'] = map_topic
    if mode == 'prior':
        p['amcl'] = {'ros__parameters': {
            'use_sim_time': True,
            'base_frame_id': 'base_footprint', 'odom_frame_id': 'odom', 'global_frame_id': 'map',
            # Omni model: a tracked (skid-steer) robot slips sideways a little when it turns on the
            # spot. The differential model reads that slip as a large heading change, spreads the
            # particles on every turn and AMCL gets lost (measured: 9 m error after one turn).
            'scan_topic': '/scan', 'robot_model_type': 'nav2_amcl::OmniMotionModel',
            'laser_model_type': 'likelihood_field', 'max_beams': 120, 'laser_max_range': 12.0,
            'min_particles': 500, 'max_particles': 2000, 'update_min_d': 0.15, 'update_min_a': 0.2,
            # odometry noise: Gazebo's odometry is exact, so small values. With the Nav2 default
            # (0.2) the particles spread on every turn and jump to look-alike places on the plan
            # (measured: a pose 5 m away fits as well as the true one in the ground-floor wings).
            # On the real robot, raise these to match its wheel/track odometry.
            'alpha1': 0.05, 'alpha2': 0.05, 'alpha3': 0.05, 'alpha4': 0.05, 'alpha5': 0.05,
            'transform_tolerance': 0.5, 'tf_broadcast': True,
            'set_initial_pose': True,
            'initial_pose': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}}}
    fd, path = tempfile.mkstemp(prefix=f'nav2_{mode}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(p, f)
    return path


def launch_setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    prior_map = os.path.expanduser(LaunchConfiguration('prior_map').perform(context))
    base = LaunchConfiguration('params_file').perform(context)
    if mode not in ('slam', 'prior', 'hybrid'):
        raise RuntimeError(f'mode must be slam, prior or hybrid (got {mode})')
    if mode != 'slam' and not os.path.exists(prior_map):
        raise RuntimeError(f'prior_map not found: {prior_map}')
    map_topic = {'slam': '/map', 'prior': '/map', 'hybrid': '/fused_map'}[mode]
    params = nav2_params(mode, base, map_topic)
    sim = {'use_sim_time': True}
    bt_xml = os.path.join(PKG, 'config', 'through_poses_no_spin.xml')
    nav_nodes = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']

    actions = [LogInfo(msg=f'[nav_experiment] mode={mode}  map for planning={map_topic}  '
                           f'prior={prior_map if mode != "slam" else "-"}')]

    if mode in ('slam', 'hybrid'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': LaunchConfiguration('slam_params_file').perform(context),
                              'use_sim_time': 'true'}.items()))
    if mode == 'hybrid':
        actions.append(Node(
            package='pathsense_description', executable='map_fusion_node.py', name='map_fusion', output='screen',
            parameters=[sim, {'prior_map': prior_map,
                              'save_dir': os.path.expanduser(LaunchConfiguration('save_dir').perform(context)),
                              'name': LaunchConfiguration('map_name').perform(context),
                              'check_alignment': True, 'align': False}]))
    if mode == 'prior':
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                 parameters=[sim, {'yaml_filename': prior_map}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen', parameters=[params, sim]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        ]

    actions += [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=[params, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
             parameters=[params, sim]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='screen',
             parameters=[params, sim], remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='screen',
             parameters=[params, sim, {'default_nav_through_poses_bt_xml': bt_xml}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[sim, {'autostart': True, 'node_names': nav_nodes}]),
        Node(package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
             parameters=[os.path.join(PKG, 'config', 'twist_mux.yaml')],
             remappings=[('cmd_vel_out', '/cmd_vel')]),
        Node(package='rviz2', executable='rviz2', output='screen', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(PKG, 'rviz', 'slam_graph.rviz')], parameters=[sim]),
    ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='slam', description='slam | prior | hybrid'),
        DeclareLaunchArgument('prior_map', default_value=os.path.join(PKG, 'maps', 'first_prior.yaml'),
                              description='plan-prior map (or a saved fused map version)'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(PKG, 'config', 'nav2_slam_params.yaml')),
        DeclareLaunchArgument('slam_params_file', default_value=os.path.join(PKG, 'config', 'slam_params.yaml')),
        DeclareLaunchArgument('save_dir', default_value='~/.pathsense/maps',
                              description='hybrid mode: where fused map versions are saved'),
        DeclareLaunchArgument('map_name', default_value='fused', description='hybrid mode: file name prefix'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])

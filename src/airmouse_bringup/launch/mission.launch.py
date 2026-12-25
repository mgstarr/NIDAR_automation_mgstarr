"""Start the full mission with one command: sim, localization, mapping, controller, safety hook,
explorer, survivor detector, survivor tagger, RViz.

    ros2 launch airmouse_bringup mission.launch.py [seed:=1] [wall_texture:=plain|textured]
        [use_lidar:=true|false] [use_ground_truth:=false] [gui:=true] [rviz:=true]
        [real_time_factor:=1.0] [detection:=true] [tagging:=true] [sim:=true]
    ros2 service call /mission/start std_srvs/srv/Trigger        # then watch /mission/state

The arena bounds (geofence for the explorer and the safety hook, reference grid for the survivor
tags) are read from the generated maze.
"""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'seed': ('0', 'Maze seed.'),
    'wall_texture': ('plain', 'Wall texture: plain or textured.'),
    'use_lidar': ('true', 'Use the optional RPLIDAR C1 2D scan.'),
    'use_ground_truth': ('false', 'Use the exact Gazebo pose instead of sensors (tests only).'),
    'use_sim_time': ('true', 'Use the simulation clock (/clock).'),
    'gui': ('true', 'Show the Gazebo window (false = headless).'),
    'rviz': ('true', 'Start RViz.'),
    'real_time_factor': ('1.0', 'Simulation speed (1.0 = real time).'),
    'detection': ('true', 'Start the survivor detector (airmouse_detection).'),
    'sim': ('true', 'Start Gazebo here (false: it runs on another computer, see optimization.md).'),
    'tagging': ('true', 'Tag detected survivors on the map (airmouse_tagging).'),
}


def launch_setup(context, *args, **kwargs) -> list:
    """Include sim, localization, navigation and detection; add the explorer and the tagger."""
    share = Path(get_package_share_directory('airmouse_bringup'))
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}

    def include(name: str, extra: dict) -> IncludeLaunchDescription:
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / name)),
            launch_arguments=extra.items())

    spec = importlib.util.spec_from_file_location('nav_launch',
                                                  share / 'launch' / 'navigation.launch.py')
    nav = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(nav)
    bounds = nav.arena_bounds(a['seed'], a['wall_texture'])
    config = share / 'config'
    explorer = Node(
        package='airmouse_nav', executable='explorer_node', name='explorer_node',
        output='screen',
        parameters=[str(config / 'explorer.yaml'), str(config / 'planner.yaml'),
                    str(config / 'controller.yaml'),
                    {'use_sim_time': a['use_sim_time'] == 'true',
                     'use_lidar': a['use_lidar'] == 'true', 'arena_bounds': bounds,
                     'check_odometry': a['use_ground_truth'] != 'true'}])
    actions = [
        include('localization.launch.py', {k: a[k] for k in ('use_lidar', 'use_ground_truth',
                                                             'use_sim_time')}),
        include('navigation.launch.py', {'use_sim_time': a['use_sim_time'], 'seed': a['seed'],
                                         'wall_texture': a['wall_texture'],
                                         'goal_planner': 'false'}),
        explorer,
    ]
    if a['sim'] == 'true':
        actions.insert(0, include('sim.launch.py', {k: a[k] for k in (
            'seed', 'wall_texture', 'use_lidar', 'use_ground_truth', 'use_sim_time', 'gui', 'rviz',
            'real_time_factor')}))
    if a['detection'] == 'true':
        actions.append(include('detection.launch.py', {'use_sim_time': a['use_sim_time']}))
    if a['tagging'] == 'true':
        actions.append(Node(
            package='airmouse_tagging', executable='survivor_tagger_node', name='survivor_tagger_node',
            output='screen',
            parameters=[str(config / 'tagging.yaml'),
                        {'use_sim_time': a['use_sim_time'] == 'true', 'arena_bounds': bounds}]))
    return actions


def generate_launch_description() -> LaunchDescription:
    """Build the launch description.

    Returns:
        A LaunchDescription with the mission arguments and nodes.
    """
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=launch_setup)])

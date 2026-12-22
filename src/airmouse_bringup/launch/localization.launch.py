"""Start RTAB-Map (Phase 2: mapping on ground-truth odometry; Phase 6: own odometry + EKF).

Example (with sim.launch.py running):
    ros2 launch airmouse_bringup localization.launch.py use_ground_truth:=true
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


# RTAB-Map's programs print several lines per camera frame, which buried the survivor messages in
# the terminal. Their text goes to their own files in ~/.ros/log/ (a crash is still reported).
QUIET = 'own_log'


def launch_setup(context: LaunchContext) -> list:
    """Build the actions once the launch arguments are known."""
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    use_lidar = arg('use_lidar').lower() == 'true'
    ground_truth = arg('use_ground_truth').lower() == 'true'
    sim_time = {'use_sim_time': arg('use_sim_time').lower() == 'true'}
    config_dir = Path(get_package_share_directory('airmouse_bringup')) / 'config'
    config = str(config_dir / 'rtabmap.yaml')
    camera = [
        ('rgb/image', '/camera/color/image_raw'),
        ('rgb/camera_info', '/camera/color/camera_info'),
        ('depth/image', '/camera/depth/image_rect_raw'),
    ]
    slam_params = {
        **sim_time,
        'subscribe_scan': use_lidar,
        'Grid/Sensor': '2' if use_lidar else '1',   # 2 = LiDAR + depth, 1 = depth only
    }
    nodes = []
    if ground_truth:
        odom_topic = '/ground_truth/odom'           # Phases 2-5: exact pose, no loop closure
    else:
        # Phase 6: odometry from sensors -> EKF -> /odom; RTAB-Map corrects drift (map -> odom).
        odom_topic = '/odom'
        # Camera (D435i colour + depth) visual odometry always runs; with the LiDAR, ICP scan
        # matching runs too and is the main source (/rtabmap/odom); the camera's motion is
        # fused by the EKF as a second source (/rtabmap/vis_odom).
        if use_lidar:
            nodes.append(Node(
                package='rtabmap_odom', executable='icp_odometry', name='icp_odometry',
                output=QUIET, parameters=[config, sim_time],
                remappings=[('scan', '/scan'), ('odom', '/rtabmap/odom')]))
        nodes.append(Node(
            package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
            output=QUIET, parameters=[config, sim_time],
            remappings=camera + [('odom', '/rtabmap/vis_odom' if use_lidar else '/rtabmap/odom')]))
        nodes.append(Node(
            package='airmouse_nav', executable='range_to_z_node', name='range_to_z_node',
            output='screen', parameters=[sim_time]))
        nodes.append(Node(
            package='robot_localization', executable='ekf_node', name='ekf_node',
            output='screen', parameters=[str(config_dir / 'ekf.yaml'), sim_time],
            remappings=[('odometry/filtered', '/odom')]))
        slam_params.update({
            # Loop closure is OFF: the map frame never moves, so survivor tags stay where they
            # were put. Nothing is lost by it: in the two full missions flown with it, the position
            # was as far off with its corrections as without (0.123 / 0.126 m, 0.159 / 0.157 m).
            #  - by appearance: the maze repeats the same wall look, and one false "been here"
            #    match moved the map 4.5 m (Phase 6 trial);
            #  - by geometry (RGBD/ProximityBySpace): set to true to switch it back on.
            'Kp/MaxFeatures': '-1',
            'RGBD/ProximityBySpace': 'false',
            'RGBD/OptimizeMaxError': '1.0',         # reject links that bend the graph
            'Vis/MaxFeatures': '600',
            'Reg/Strategy': '1' if use_lidar else '0',          # refine links with ICP / visual
            # Do NOT refine consecutive links with ICP: matching flat 2D scans in 6 DoF shifted
            # the map frame (0.21 m RMS, 0.14 m in height). EKF odometry alone is ~0.02-0.06 m.
            'RGBD/NeighborLinkRefining': 'false',
            'RGBD/LinearUpdate': '0.05',
            'RGBD/AngularUpdate': '0.05',
            'Icp/VoxelSize': '0.05',
            'Icp/MaxCorrespondenceDistance': '0.15',
            'Icp/CorrespondenceRatio': '0.4',       # accept only well-overlapping scan matches
        })
    # Tuning hook: AIRMOUSE_SLAM_OVERRIDES="Key=value,Key2=value2" overrides RTAB-Map parameters
    # for one run (used by the Phase 6 tuning runs; unset in normal use).
    for item in filter(None, os.environ.get('AIRMOUSE_SLAM_OVERRIDES', '').split(',')):
        key, value = item.split('=', 1)
        slam_params[key.strip()] = value.strip()
    nodes.append(Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap', output=QUIET,
        arguments=['--delete_db_on_start'],
        parameters=[config, slam_params],
        remappings=camera + [('scan', '/scan'), ('odom', odom_topic), ('map', '/map')]))
    return nodes


def generate_launch_description() -> LaunchDescription:
    """Build the launch description.

    Returns:
        A LaunchDescription that starts RTAB-Map.
    """
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_lidar', default_value='true',
            description='Use the optional RPLIDAR C1 2D scan.'),
        DeclareLaunchArgument(
            'use_ground_truth', default_value='false',
            description='Use the Gazebo ground-truth pose instead of RTAB-Map + EKF (Phases 2-5).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the simulation clock (/clock).'),
        OpaqueFunction(function=launch_setup),
    ])

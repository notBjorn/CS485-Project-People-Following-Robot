"""Follow a person with the camera: YOLO detection + depth + tracking, then the same
follower and limits as UWB following.

The follower is uwb_follower's code, run as person_follower and fed the camera's target
(person_tracker's /person/target_odom) instead of UWB's. So it keeps the same distances
as uwb_follow.launch.py: it slows within 6 ft of the person, stops 2 ft from them
(robot's edge to their body), backs away if they come closer, steps aside when they walk
at it, slows and stops for obstacles, and gets itself unstuck. Two differences, both
from the camera: it measures to the person's body centre (person_radius_m 0.2, so the
2 ft is still to their surface), and when it loses them it turns on the spot to look
for them (search_turn_rate), since the camera only sees ahead.

The follower's commands go through safety_guard (/cmd_vel_unsafe -> /cmd_vel), which
also stops the robot short of low things the depth camera sees and the LiDAR misses.

Run alongside sim.launch.py (the TurtleBot 4 undocked first: scripts/launch_camera_follow.sh
detects the robot, undocks a TurtleBot 4 and then runs this).

    ros2 launch people_follower camera_follow.launch.py                      # TIAGo
    ros2 launch people_follower camera_follow.launch.py robot:=turtlebot4
    ros2 launch people_follower camera_follow.launch.py robot:=turtlebot4 noise:=true
    ros2 launch people_follower camera_follow.launch.py start_enabled:=false
    ros2 launch people_follower camera_follow.launch.py safety_guard:=false

Per robot, as uwb_follow.launch.py: robot_radius_m TIAGo 0.27 m, TurtleBot 4 0.18 m;
max_linear TIAGo 1.0 m/s, TurtleBot 4 0.3 m/s. follow_distance defaults to the least
that keeps 2 ft: robot_radius_m + 0.2 + 0.61 (TIAGo 1.08 m, TurtleBot 4 0.99 m).
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LAUNCH_DIR = os.path.join(get_package_share_directory('people_follower'), 'launch')

PERSON_RADIUS = 0.2   # person_localizer's body_radius: its position is the body's centre
PERSON_STOP = 0.61    # the follower's person_stop_m (2 ft)
DEFAULTS = {
    'tiago': {'robot_radius_m': 0.27, 'max_linear': 1.0},
    'turtlebot4': {'robot_radius_m': 0.18, 'max_linear': 0.3},
}


def camera_topics(robot, noise):
    """person_detector.launch.py's camera topics, so both launch files agree."""
    spec = importlib.util.spec_from_file_location(
        'person_detector_launch', os.path.join(LAUNCH_DIR, 'person_detector.launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.camera_topics(robot, noise)


def launch_nodes(context):
    robot = LaunchConfiguration('robot').perform(context)
    noise = LaunchConfiguration('noise').perform(context) == 'true'
    guard = LaunchConfiguration('safety_guard').perform(context) == 'true'
    defaults = DEFAULTS[robot]
    follow_distance = LaunchConfiguration('follow_distance').perform(context)
    follow_distance = (float(follow_distance) if follow_distance
                       else defaults['robot_radius_m'] + PERSON_RADIUS + PERSON_STOP)
    max_linear = LaunchConfiguration('max_linear').perform(context)

    nodes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(LAUNCH_DIR, 'person_detector.launch.py')),
            launch_arguments=[('robot', robot), ('noise', 'true' if noise else 'false')]),
        Node(
            package='people_follower', executable='uwb_follower', name='person_follower',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'person_topic': '/person/target_odom',
                'velocity_topic': '/person/target_velocity',
                'uncertainty_topic': '',
                'trail_topic': '/person/trail',
                'cmd_topic': '/cmd_vel_unsafe' if guard else '/cmd_vel',
                'follow_distance': follow_distance,
                'robot_radius_m': defaults['robot_radius_m'],
                'person_radius_m': PERSON_RADIUS,
                'max_linear': float(max_linear) if max_linear else defaults['max_linear'],
                'search_turn_rate': 0.5,
                'trail_jump_m': 1.0,
                # person_tracker keeps a target 2 s after it was last seen; lost after that
                'lost_after_s': 0.5,
                'start_enabled': LaunchConfiguration('start_enabled').perform(context) == 'true',
            }]),
    ]
    if guard:
        camera = camera_topics(robot, noise)
        nodes.append(Node(
            package='people_follower', executable='safety_guard', output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_radius': defaults['robot_radius_m'],
                'depth_topic': camera['depth'],
                'camera_info_topic': camera['info'],
                'camera_optical_frame': camera['optical_frame'],
            }]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='tiago', choices=list(DEFAULTS),
                              description='Robot being simulated'),
        DeclareLaunchArgument('noise', default_value='false', choices=['true', 'false'],
                              description='Add real-world camera and detection errors '
                                          '(TurtleBot 4 only)'),
        DeclareLaunchArgument('follow_distance', default_value='',
                              description="Metres from the robot's centre to the person's, "
                                          'along their path (default: the least that keeps '
                                          '2 ft: TIAGo 1.08, TurtleBot 4 0.99)'),
        DeclareLaunchArgument('max_linear', default_value='',
                              description="Follower's top speed in m/s (default: TIAGo 1.0, "
                                          'TurtleBot 4 0.3)'),
        DeclareLaunchArgument('start_enabled', default_value='true', choices=['true', 'false'],
                              description='false: the follower waits for ~/enable'),
        DeclareLaunchArgument('safety_guard', default_value='true', choices=['true', 'false'],
                              description='Send the follower through safety_guard'),
        OpaqueFunction(function=launch_nodes),
    ])

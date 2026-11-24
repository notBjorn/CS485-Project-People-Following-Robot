"""Detect household objects in the robot's camera with YOLO (object_detection node).

Run alongside the simulation. The node imports Ultralytics, which lives in the
virtual environment made by scripts/setup_yolo.sh, so it is started with that
environment's Python.

    ros2 launch people_follower object_detection.launch.py                  # TIAGo
    ros2 launch people_follower object_detection.launch.py robot:=turtlebot4
    ros2 launch people_follower object_detection.launch.py confidence:=0.3

Boxes: /object_detection/detections (vision_msgs/Detection2DArray)
Picture with the boxes drawn: /object_detection/annotated_image
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# scripts/env.sh sets PROJECT_ROOT and YOLO_VENV. Without it, find the project from this
# file's installed location: <project>/install/people_follower/share/people_follower/launch
PROJECT_ROOT = os.environ.get(
    'PROJECT_ROOT',
    os.path.abspath(os.path.join(os.path.dirname(__file__), *['..'] * 5)))

# Each robot's RGB camera topic.
CAMERA_TOPICS = {
    'tiago': '/head_front_camera/rgb/image_raw',
    'turtlebot4': '/oakd/rgb/preview/image_raw',
}


def launch_nodes(context):
    robot = LaunchConfiguration('robot').perform(context)
    image_topic = LaunchConfiguration('image_topic').perform(context) or CAMERA_TOPICS[robot]
    venv_python = os.path.join(
        os.environ.get('YOLO_VENV', os.path.join(PROJECT_ROOT, '.venv-yolo')), 'bin', 'python3')
    if not os.path.exists(venv_python):
        raise RuntimeError(f'No YOLO environment at {venv_python}: run ./scripts/setup_yolo.sh')
    return [Node(
        package='people_follower',
        executable='object_detection',
        name='object_detection_node',
        output='screen',
        prefix=venv_python,
        parameters=[{
            'use_sim_time': True,
            'model_path': LaunchConfiguration('model'),
            'confidence': ParameterValue(LaunchConfiguration('confidence'), value_type=float),
            'image_topic': image_topic,
        }],
    )]


def generate_launch_description():
    default_model = os.path.join(
        get_package_share_directory('people_follower'), 'models', 'homeobjects_pilot_best.pt')
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='tiago', choices=list(CAMERA_TOPICS),
                              description='Which robot\'s camera to use'),
        DeclareLaunchArgument('image_topic', default_value='',
                              description='Camera topic (default: the robot\'s RGB camera)'),
        DeclareLaunchArgument('model', default_value=default_model,
                              description='YOLO model file'),
        DeclareLaunchArgument('confidence', default_value='0.5',
                              description='Minimum detection confidence'),
        OpaqueFunction(function=launch_nodes),
    ])

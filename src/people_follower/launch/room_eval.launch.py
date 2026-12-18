"""Room context evaluation: two YOLO models side by side, each feeding its own room_context.

For each model in MODELS, starts
  - object_detection (YOLO on the robot's RGB camera), its detections remapped to
    /room_eval/<tag>/detections and its picture to /room_eval/<tag>/annotated_image
  - room_context (room from the objects seen), reading those detections and publishing
    its room on /room_eval/<tag>/room (std_msgs/String, 2 Hz)
so both models see the same frames in the same run. Used by scripts/room_eval.sh.

    ros2 launch people_follower room_eval.launch.py              # TIAGo's head camera
    ros2 launch people_follower room_eval.launch.py robot:=turtlebot4

Models: household = models/homeobjects_pilot_best.pt (the project's fine-tuned
household model); coco = <project>/models/yolo26n.pt (COCO-pretrained, set up by
scripts/setup_yolo.sh yolo26n.pt).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROJECT_ROOT = os.environ.get(
    'PROJECT_ROOT',
    os.path.abspath(os.path.join(os.path.dirname(__file__), *['..'] * 5)))
CAMERA_TOPICS = {
    'tiago': '/head_front_camera/rgb/image_raw',
    'turtlebot4': '/oakd/rgb/preview/image_raw',
}


def models():
    share = get_package_share_directory('people_follower')
    return {
        'household': os.path.join(share, 'models', 'homeobjects_pilot_best.pt'),
        'coco': os.path.join(PROJECT_ROOT, 'models', 'yolo26n.pt'),
    }


def launch_nodes(context):
    robot = LaunchConfiguration('robot').perform(context)
    confidence = float(LaunchConfiguration('confidence').perform(context))
    venv_python = os.path.join(
        os.environ.get('YOLO_VENV', os.path.join(PROJECT_ROOT, '.venv-yolo')), 'bin', 'python3')
    if not os.path.exists(venv_python):
        raise RuntimeError(f'No YOLO environment at {venv_python}: run ./scripts/setup_yolo.sh')
    nodes = []
    for tag, model in models().items():
        if not os.path.exists(model):
            raise RuntimeError(f'No {tag} model at {model}')
        detections = f'/room_eval/{tag}/detections'
        nodes += [
            Node(package='people_follower', executable='object_detection',
                 name=f'object_detection_{tag}', output='screen', prefix=venv_python,
                 parameters=[{'use_sim_time': True, 'model_path': model,
                              'confidence': confidence,
                              'image_topic': CAMERA_TOPICS[robot]}],
                 remappings=[('/object_detection/detections', detections),
                             ('/object_detection/annotated_image',
                              f'/room_eval/{tag}/annotated_image')]),
            Node(package='people_follower', executable='room_context',
                 name=f'room_context_{tag}', output='screen',
                 parameters=[{'use_sim_time': True}],
                 remappings=[('/object_detection/detections', detections),
                             ('/room_context/current_room', f'/room_eval/{tag}/room')]),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='tiago', choices=list(CAMERA_TOPICS)),
        DeclareLaunchArgument('confidence', default_value='0.5',
                              description='YOLO confidence threshold (object_detection)'),
        OpaqueFunction(function=launch_nodes),
    ])

"""Detect people in the camera image with YOLO and place them relative to the robot.

Run alongside sim.launch.py. Starts:
  - person_detector: YOLO boxes on /person/detections. It imports Ultralytics, which
    lives in the virtual environment made by scripts/setup_yolo.sh, so it is started
    with that environment's Python.
  - person_localizer: box + depth image -> position in base_link on
    /person/detections_3d (system Python; it doesn't need YOLO).
  - person_tracker: smooths those over time per person (Kalman filter in odom) and
    picks the target: /person/tracks, /person/target_odom, /person/target_velocity.

    ros2 launch people_follower person_detector.launch.py                   # TIAGo
    ros2 launch people_follower person_detector.launch.py robot:=turtlebot4
    ros2 launch people_follower person_detector.launch.py model:=/path/to/yolo11n.pt
    ros2 launch people_follower person_detector.launch.py robot:=turtlebot4 noise:=true

Cameras: TIAGo's head camera (640x480 RGB with a registered depth image, 1.12 m up,
looking level) or the TurtleBot 4's OAK-D (320x240 preview). noise:=true (sensor_noise:
real-world camera and detection errors) is for the OAK-D only.
"""

import os

from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PROJECT_ROOT = os.environ.get(
    'PROJECT_ROOT',
    os.path.abspath(os.path.join(os.path.dirname(__file__), *['..'] * 5)))

# Each robot's camera: colour image, depth image registered to it, its camera_info, and
# the optical frame they are in. camera_follow.launch.py uses these too.
CAMERAS = {
    'tiago': {
        'image': '/head_front_camera/rgb/image_raw',
        'depth': '/head_front_camera/depth_registered/image_raw',
        'info': '/head_front_camera/rgb/camera_info',
        'optical_frame': 'head_front_camera_rgb_optical_frame',
    },
    'turtlebot4': {
        'image': '/oakd/rgb/preview/image_raw',
        'depth': '/oakd/rgb/preview/depth',
        'info': '/oakd/rgb/preview/camera_info',
        'optical_frame': 'oakd_rgb_camera_optical_frame',
    },
}
NOISY = {   # sensor_noise's copies of the OAK-D topics
    'image': '/oakd_noisy/rgb/preview/image_raw',
    'depth': '/oakd_noisy/rgb/preview/depth',
}


def camera_topics(robot, noise):
    """The camera topics the perception nodes read, for this robot."""
    camera = dict(CAMERAS[robot])
    if noise:
        if robot != 'turtlebot4':
            raise RuntimeError('noise:=true needs robot:=turtlebot4: sensor_noise only '
                               "copies the OAK-D's topics")
        camera.update(NOISY)
    return camera


def launch_nodes(context):
    robot = LaunchConfiguration('robot').perform(context)
    noise = LaunchConfiguration('noise').perform(context) == 'true'
    camera = camera_topics(robot, noise)
    venv_python = os.path.join(
        os.environ.get('YOLO_VENV', os.path.join(PROJECT_ROOT, '.venv-yolo')), 'bin', 'python3')
    detector = Node(
        package='people_follower', executable='person_detector', output='screen',
        prefix=venv_python,
        parameters=[{
            'use_sim_time': True,
            'model': LaunchConfiguration('model'),
            'confidence': ParameterValue(LaunchConfiguration('confidence'), value_type=float),
            'image_topic': camera['image'],
            'detections_topic': '/person/detections_clean' if noise else '/person/detections',
        }])
    localizer = Node(
        package='people_follower', executable='person_localizer', output='screen',
        parameters=[{
            'use_sim_time': True,
            'depth_topic': camera['depth'],
            'camera_info_topic': camera['info'],
            'camera_optical_frame': camera['optical_frame'],
        }])
    tracker = Node(
        package='people_follower', executable='person_tracker', output='screen',
        parameters=[{'use_sim_time': True}])
    nodes = [detector, localizer, tracker]
    if noise:
        nodes.append(Node(
            package='people_follower', executable='sensor_noise', output='screen',
            parameters=[LaunchConfiguration('noise_params'), {'use_sim_time': True}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='tiago', choices=list(CAMERAS),
                              description='Robot whose camera to use'),
        DeclareLaunchArgument('model',
                              default_value=os.path.join(PROJECT_ROOT, 'models', 'yolo26n.pt'),
                              description='YOLO model file (scripts/setup_yolo.sh yolo26n.pt '
                                          'downloads it)'),
        DeclareLaunchArgument('confidence', default_value='0.4',
                              description='Minimum detection confidence'),
        DeclareLaunchArgument('noise', default_value='false', choices=['true', 'false'],
                              description='Add real-world camera and detection errors '
                                          '(sensor_noise, config/sensor_noise.yaml; '
                                          'TurtleBot 4 only)'),
        DeclareLaunchArgument('noise_params',
                              default_value=os.path.join(
                                  get_package_share_directory('people_follower'),
                                  'config', 'sensor_noise.yaml'),
                              description='Parameters for sensor_noise'),
        OpaqueFunction(function=launch_nodes),
    ])

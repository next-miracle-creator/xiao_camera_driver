from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='xiao_camera_driver',
            executable='http_camera_node',
            name='http_camera_node',
            output='screen'
        )
    ])
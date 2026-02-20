from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='ir_converter',
            executable='ir_converter_node',
            name='ir_sensor_converter',
            output='screen',
            # Add parameters here if needed
        ),
    ])

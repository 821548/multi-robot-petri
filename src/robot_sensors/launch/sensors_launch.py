from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='robot_sensors',
            executable='imu_node',
            name='imu_node',
            output='screen'
        ),
        Node(
            package='robot_sensors',
            executable='sensor_ultrasonidos_node',
            name='sensor_ultrasonidos_node',
            output='screen'
        )
    ])

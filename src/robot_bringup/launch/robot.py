from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # IMU
        Node(
            package='robot_sensors',
            executable='imu_node',
            name='imu_node',
            output='screen'
        ),

        # Ultrasonidos (usa el entry point que tienes en setup.py)
        Node(
            package='robot_sensors',
            executable='sensor_ultrasonidos_node',
            name='sensor_ultrasonidos',
            output='screen'
        ),

        # Control de motores
        Node(
            package='robot_control',
            executable='motor_controller',
            name='motor_controller',
            output='screen'
        ),

        # Seguidor de línea
        Node(
            package='robot_vision',
            executable='line_follower',
            name='line_follower',
            output='screen'
        ),
    ])

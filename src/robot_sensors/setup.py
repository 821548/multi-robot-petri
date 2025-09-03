from setuptools import setup

package_name = 'robot_sensors'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
data_files=[
    ('share/ament_index/resource_index/packages',
     ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    ('share/' + package_name + '/launch', ['launch/sensors_launch.py']),
],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tu_nombre',
    maintainer_email='tu_email@example.com',
    description='Paquete ROS 2 con nodo IMU y sensores ultrasónicos',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_node = robot_sensors.imu_node:main',
            'sensor_ultrasonidos_node = robot_sensors.sensor_ultrasonidos:main',
        ],
    },
)

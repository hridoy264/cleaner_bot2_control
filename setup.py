from setuptools import find_packages, setup

package_name = 'cleaner_bot2_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Cleaner Bot Project',
    maintainer_email='cleanerbot@example.com',
    description='Sensor processing, safety, and motion control nodes for cleaner_bot2.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_processor = cleaner_bot2_control.lidar_processor:main',
            'tof_processor = cleaner_bot2_control.tof_processor:main',
            'camera_processor = cleaner_bot2_control.camera_processor:main',
            'cmd_vel_mux = cleaner_bot2_control.cmd_vel_mux:main',
            'emergency_stop = cleaner_bot2_control.emergency_stop:main',
            'safety_controller = cleaner_bot2_control.safety_controller:main',
            'reactive_navigator = cleaner_bot2_control.reactive_navigator:main',
            'coverage_controller = cleaner_bot2_control.coverage_controller:main',
            'velocity_test = cleaner_bot2_control.velocity_test:main',
            'sensor_watchdog = cleaner_bot2_control.sensor_watchdog:main',
            'keyboard_teleop = cleaner_bot2_control.keyboard_teleop:main',
        ],
    },
)

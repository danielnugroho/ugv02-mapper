import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ugv_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={'ugv_bringup': ['ugv02_original.yaml']},
    data_files=[
        # Package index
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        
        # Package manifest
        ('share/' + package_name, ['package.xml']),
        
        # Launch files - include ALL launch files (both old and new)
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        
        # URDF files
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
	
        # Config files (ekf.yaml, slam_toolbox_online_sync.yaml, rover_params.yaml)
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.xml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UGV02 Developer',
    maintainer_email='developer@ugv02.local',
    description='UGV02 Geospatial Rover - Core Bringup Package',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            # ESP32 serial bridge - handles motor commands and odometry
            'serial_bridge = ugv_bringup.serial_bridge:main',
            
            # Keyboard teleop control (WASD)
            'wasd_teleop = ugv_bringup.wasd_teleop:main',
            
            # Curses-based dashboard for monitoring
            'ugv_dashboard = ugv_bringup.ugv_dashboard:main',
            
            # Ultrasonic-based obstacle detection
            'virtual_bumper = ugv_bringup.virtual_bumper:main',
            
            # LiDAR-based obstacle detection (360° safety zones)
            'laser_safety = ugv_bringup.laser_safety:main',
            
            # BNO085 9-DOF IMU driver (orientation, gyro, accel)
            'bno085_imu = ugv_bringup.bno085_imu:main',

            # Calibration and testing
            'square_test = ugv_bringup.square_test:main',
            'straight_test = ugv_bringup.straight_test:main',

            # Autonomous mission execution from plain-text command files
            'mission_executor = ugv_bringup.mission_executor:main',
        ],
    },
)

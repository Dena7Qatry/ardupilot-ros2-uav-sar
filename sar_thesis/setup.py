from setuptools import find_packages, setup

package_name = 'sar_thesis'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/sar_mission.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dena',
    maintainer_email='dena@todo.todo',
    description='Autonomous UAV SAR mission FSM and YOLOv8n-pose detection for ArduPilot SITL',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sar_mission_node = sar_thesis.sar_mission_node:main',
            'yolo_detection_node = sar_thesis.yolo_detection_node:main',
        ],
    },
)

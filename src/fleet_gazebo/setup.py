from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'fleet_gazebo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'models'), glob('models/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='letrunghieu',
    maintainer_email='user@todo.todo',
    description='Fleet management simulation in ROS 2 Jazzy and Gazebo Harmonic',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_avoidance = fleet_gazebo.obstacle_avoidance:main',
            'task_manager = fleet_gazebo.task_manager:main',
            'fault_injector = fleet_gazebo.fault_injector:main',
            'run_benchmark = fleet_gazebo.run_benchmark:main',
            'plot_results = fleet_gazebo.plot_results:main',
        ],
    },
)

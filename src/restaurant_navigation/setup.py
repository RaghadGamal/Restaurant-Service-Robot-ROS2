from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'restaurant_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='raghad',
    maintainer_email='raghad@todo.todo',
    description='Delivery manager, A* planner and go-to-goal controller for the waiter robot.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'astar_planner = restaurant_navigation.astar_planner:main',
            'go_to_goal = restaurant_navigation.go_to_goal:main',
            'delivery_manager = restaurant_navigation.delivery_manager:main',
        ],
    },
)

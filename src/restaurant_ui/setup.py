from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'restaurant_ui'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'web'), glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='raghad',
    maintainer_email='raghad@todo.todo',
    description='Web page for sending table orders to the waiter robot.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'order_ui = restaurant_ui.order_ui:main',
        ],
    },
)

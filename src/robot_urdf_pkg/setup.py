from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'robot_urdf_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),

        (
            'share/' + package_name,
            ['package.xml']
        ),

        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')
        ),

        (
            os.path.join('share', package_name, 'urdf'),
            glob('urdf/*')
        ),

        (
            os.path.join('share', package_name, 'config'),
            glob('config/*')
        ),

        (
            os.path.join('share', package_name, 'worlds'),
            glob('worlds/*')
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='hassan',

    maintainer_email='your_email@example.com',

    description='Simple 4 wheel robot',

    license='Apache License 2.0',

    tests_require=['pytest'],

    entry_points={
        'console_scripts': [],
    },
)

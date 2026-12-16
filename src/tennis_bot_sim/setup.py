
from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tennis_bot_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),

        ('share/' + package_name,
         ['package.xml']),

        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.py')),

        (os.path.join('share', package_name, 'urdf'),
         glob('urdf/*.urdf.xacro')),

        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.sdf')),

        (os.path.join('share', package_name, 'config'),
         glob('config/*')),

        (os.path.join('share', package_name, 'models'),
         glob('tennis_bot_sim/models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fabiha',
    maintainer_email='yavi0001@umn.edu',
    description='Gazebo world, robot model, sensors and ball pickup.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ball_spawner = tennis_bot_sim.ball_spawner:main',
            'ball_storage = tennis_bot_sim.ball_storage:main',
            'ball_pickup = tennis_bot_sim.ball_pickup:main',
        ],
    },
)

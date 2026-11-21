from glob import glob

from setuptools import find_packages, setup

package_name = 'tennis_bot_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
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
            'ball_pickup = tennis_bot_sim.ball_pickup:main',
        ],
    },
)

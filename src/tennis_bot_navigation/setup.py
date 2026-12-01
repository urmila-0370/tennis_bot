from glob import glob

from setuptools import find_packages, setup

package_name = 'tennis_bot_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tasneem',
    maintainer_email='abdul909@umn.edu',
    description='Nav2 and the collect-balls behavior.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ball_collector = tennis_bot_navigation.ball_collector:main',
            'fake_pickup_server = tennis_bot_navigation.fake_pickup_server:main',
            'fake_storage_server = tennis_bot_navigation.fake_storage_server:main',
            'fake_ball_publisher = tennis_bot_navigation.fake_ball_publisher:main',
        ],
    },
)

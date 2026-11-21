from glob import glob

from setuptools import find_packages, setup

package_name = 'tennis_bot_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Urmila',
    maintainer_email='loona022@umn.edu',
    description='Tennis ball detection and 3D position.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ball_detector_node = tennis_bot_vision.ball_detector_node:main',
        ],
    },
)

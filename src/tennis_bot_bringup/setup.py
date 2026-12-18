from glob import glob

from setuptools import find_packages, setup

package_name = 'tennis_bot_bringup'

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
    maintainer='Tennis Bot Team',
    maintainer_email='loona022@umn.edu',
    description='Launch files that start everything together.',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)

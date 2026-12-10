from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'gem_lane_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.py'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.rviz'))),
        (os.path.join('share', package_name, 'data'), glob(os.path.join('data', '*.json'))),
        (
            os.path.join('share', package_name, 'data', 'checkpoints'),
            glob(os.path.join('data', 'checkpoints', '*.pth')),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ziyi Wang',
    maintainer_email='ziyi@example.com',
    description='Isolated E2 lane-following perception and PACMod control nodes.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lane_perception = gem_lane_control.lane_perception:main',
            'cv_lane_perception = gem_lane_control.cv_lane_perception:main',
            'gnss_pure_pursuit = gem_lane_control.gnss_pure_pursuit:main',
            'pacmod_lane_controller = gem_lane_control.pacmod_lane_controller:main',
        ],
    },
)

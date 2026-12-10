from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'gem_object_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.py'))),
        (os.path.join('share', package_name, 'model'), glob(os.path.join('model', '*.pt'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ziyi Wang',
    maintainer_email='ziyi@example.com',
    description='Standalone camera object perception nodes for RViz visualization.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pedestrian_detector = gem_object_perception.pedestrian_detector:main',
            'traffic_sign_detector = gem_object_perception.traffic_sign_detector:main',
        ],
    },
)

import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mentorpi_follow'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='pi@todo.todo',
    description='Active-vision person following with 2-DOF gimbal mono camera + Gemini 2 + lidar fusion',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'person_detector_node = mentorpi_follow.detector_node:main',
            'person_follower_node = mentorpi_follow.follower_node:main',
        ],
    },
)

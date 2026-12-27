from setuptools import find_packages, setup

package_name = 'mentorpi_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='zhiheng.luo2@gmail.com',
    description='Lightweight self-contained 2D autonomous navigation for MentorPi.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'nav_node = mentorpi_nav.nav_node:main',
        ],
    },
)

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'week_9'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'maps'),
            glob(os.path.join('maps', '*.yaml')) + glob(os.path.join('maps', '*.pgm'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='pedro.ribeiro@york.ac.uk',
    description=('Navigating a simulated TurtleBot3 with Nav2, from nodes using '
                 'nav2_simple_commander'),
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_controller = week_9.robot_controller:main',
            'task2 = week_9.task2_sketch:main',
            'demo_security = week_9.demos.demo_security:main',
            'demo_picking = week_9.demos.demo_picking:main',
            'demo_inspection = week_9.demos.demo_inspection:main',
            'demo_recoveries = week_9.demos.demo_recoveries:main',
        ],
    },
)

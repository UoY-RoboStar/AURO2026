from setuptools import find_packages, setup

package_name = 'week_9_solution'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pedro Ribeiro',
    maintainer_email='pedro.ribeiro@york.ac.uk',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'autonomous_navigation = week_9_solution.autonomous_navigation:main',
            'autonomous_navigation_multithreaded = week_9_solution.autonomous_navigation_multithreaded:main',
            'task2 = week_9_solution.task2:main',
            'task3 = week_9_solution.task3:main',
            'task4 = week_9_solution.task4:main',
            'task5 = week_9_solution.task5:main',
            'task8 = week_9_solution.task8:main',
        ],
    },
)

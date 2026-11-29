import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'week_8_solution'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Each maps/<task> folder, so maps work as package://week_8_solution/maps/<task>/...
        *[(os.path.join('share', package_name, folder),
           [f for f in glob(os.path.join(folder, '*')) if os.path.isfile(f)])
          for folder in sorted(glob('maps/*')) if os.path.isdir(folder)],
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
            'week_8 = week_8_solution.week_8:main'
        ],
    },
)

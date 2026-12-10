from glob import glob

from setuptools import find_packages, setup

package_name = 'path_planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ee106a-afh',
    maintainer_email='135763974+Kwahl-ee@users.noreply.github.com',
    description='Sweeps the table, then plans the moves for a recipe',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'planner = path_planning.planner_node:main',
            'run_logger = path_planning.run_logger:main',
            'repose_test = path_planning.repose_test:main',
        ],
    },
)

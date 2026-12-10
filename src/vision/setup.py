from glob import glob

from setuptools import find_packages, setup

package_name = 'vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('vision/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ee106a-afh',
    maintainer_email='135763974+Kwahl-ee@users.noreply.github.com',
    description='Finds the cups and the shaker for the planner',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hsv_tuner = vision.hsv_tuner:main',
            'bead_level = vision.bead_level:main',
            'cup_vision = vision.cup_vision:main',
            'vision_node = vision.vision_node:main',
            'metal_check = vision.metal_check:main',
        ],
    },
)

from glob import glob

from setuptools import find_packages, setup

package_name = 'execution'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ee106a-afh',
    maintainer_email='135763974+Kwahl-ee@users.noreply.github.com',
    description='Moves the arm to poses and opens or closes the gripper',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ik = execution.ik:main',
            'arm_executor = execution.arm_executor:main',
        ],
    },
)

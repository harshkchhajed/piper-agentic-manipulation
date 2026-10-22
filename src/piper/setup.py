from setuptools import find_packages, setup
import glob
import sys
import os
from glob import glob

package_name = 'piper'

python_version = f'{sys.version_info.major}.{sys.version_info.minor}'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Harsh Chhajed',
    maintainer_email='harshchhajed302002@gmail.com',
    description='ROS 2 driver node for the AgileX PiPER arm (CAN, via piper_sdk)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'piper_single_ctrl = piper.piper_ctrl_single_node:main',
            'piper_read_slave_joint = piper.piper_read_slave_joint:main',
            'test_arm_hardware = piper.test_arm_hardware:main',
        ],
    },
)

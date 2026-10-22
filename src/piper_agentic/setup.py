from glob import glob
from setuptools import setup

package_name = 'piper_agentic'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/config', glob('config/*')),
        # the pick / probe / camera / recording tools import each other by file name, so they are installed side by
        # side as executables: ros2 run piper_agentic <script>.py
        ('lib/' + package_name, glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Harsh Chhajed',
    maintainer_email='harshchhajed302002@gmail.com',
    description='Agentic pick-and-place tools for the AgileX PiPER arm',
    license='MIT',
    tests_require=['pytest'],
)

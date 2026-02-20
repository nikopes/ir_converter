from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ir_converter'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'resource'), glob('resource/*.yaml')),
        (os.path.join('share', package_name), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tro',
    maintainer_email='tro@todo.todo',
    description='IR sensor converter for ROS 2: publishes LaserScan from IR sensors',
    license='Apache License 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # FIX: Link executable name to the correct Python file name (ir_to_pointcloud)
            'ir_converter_node = ir_converter.ir_to_pointcloud:main', 
        ],
    },
)

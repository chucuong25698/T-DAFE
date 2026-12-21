from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'multi_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Install launch files
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.xml'))),
        # Install configuration files
        (os.path.join('share', package_name, 'params'),
            glob(os.path.join('params', '*.yaml'))),
        # Install utility scripts
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.py'))),
        # Install RViz configuration files
        (os.path.join('share', package_name, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
        # Install robot models
        (os.path.join('share', package_name, 'models'),
            glob(os.path.join('models', '*.sdf'))),
        # Install Gazebo world assets
        *[
            (
                os.path.join('share', package_name, os.path.dirname(path)),
                [path],
            )
            for path in glob(os.path.join('worlds', '*', '*'))
        ],
    ],
    install_requires=['setuptools', 'setuptools_scm'],
    zip_safe=True,
    maintainer='chucuong',
    maintainer_email='tdafe-maintainers@example.org',
    description='Multi-robot SLAM simulation with Turtlebot3 and Gazebo',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'map_tf_broadcaster=multi_robot.map_tf_broadcaster:main',
        ],
    },
)

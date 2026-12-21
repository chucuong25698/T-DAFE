import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'fl_dag_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chucuong',
    maintainer_email='tdafe-maintainers@example.org',
    description='Bringup overlay for FL-DAG on an existing multi-robot simulation.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'benchmark_runner = fl_dag_bringup.benchmark_runner:main',
            'benchmark_analyzer = fl_dag_bringup.benchmark_analysis:main',
        ],
    },
)

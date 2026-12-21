import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'fl_dag'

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
    description='DAG-based frontier lifecycle synchronization.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'frontier_intake_node = fl_dag.nodes.frontier_intake_node:main',
            'frontier_free_space_validator_node = '
            'fl_dag.nodes.frontier_free_space_validator_node:main',
            'frontier_lifecycle_node = fl_dag.nodes.frontier_lifecycle_node:main',
            'dag_block_builder_node = fl_dag.nodes.dag_block_builder_node:main',
            'dag_store_node = fl_dag.nodes.dag_store_node:main',
            'dag_sync_node = fl_dag.nodes.dag_sync_node:main',
            'missing_block_recovery_node = fl_dag.nodes.missing_block_recovery_node:main',
            'dag_event_replay_node = fl_dag.nodes.dag_event_replay_node:main',
            'frontier_state_inference_node = fl_dag.nodes.frontier_state_inference_node:main',
            'frontier_selector_node = fl_dag.nodes.frontier_selector_node:main',
            'cresr_selector_node = fl_dag.nodes.cresr_selector_node:main',
            'completion_region_estimator_node = fl_dag.nodes.completion_region_estimator_node:main',
            'growth_direction_estimator_node = fl_dag.nodes.growth_direction_estimator_node:main',
            'territory_aware_selector_node = fl_dag.nodes.territory_aware_selector_node:main',
            'mission_coordinator_node = fl_dag.nodes.mission_coordinator_node:main',
            'dag_viewer_node = fl_dag.nodes.dag_viewer_node:main',
        ],
    },
)

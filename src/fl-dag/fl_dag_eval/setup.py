import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'fl_dag_eval'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chucuong',
    maintainer_email='tdafe-maintainers@example.org',
    description='Evaluation and metric monitoring for FL-DAG experiments.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'run_manifest_node = fl_dag_eval.run_manifest_node:main',
            'network_impairment_relay_node = fl_dag_eval.network_impairment_relay_node:main',
            'ground_truth_registry_node = fl_dag_eval.ground_truth_registry_node:main',
            'block_metrics_node = fl_dag_eval.block_metrics_node:main',
            'frontier_matcher_node = fl_dag_eval.frontier_matcher_node:main',
            'synchronization_evaluator_node = fl_dag_eval.synchronization_evaluator_node:main',
            'coordination_metrics_node = fl_dag_eval.coordination_metrics_node:main',
            'causal_trace_recorder_node = fl_dag_eval.causal_trace_recorder_node:main',
            'territory_metrics_node = fl_dag_eval.territory_metrics_node:main',
            'assignment_consistency_monitor_node = fl_dag_eval.assignment_consistency_monitor_node:main',
            'coverage_bandwidth_node = fl_dag_eval.coverage_bandwidth_node:main',
            'resource_monitor_node = fl_dag_eval.resource_monitor_node:main',
            'robot_activity_monitor_node = fl_dag_eval.robot_activity_monitor_node:main',
            'experiment_supervisor_node = fl_dag_eval.experiment_supervisor_node:main',
            'result_summary_node = fl_dag_eval.result_summary_node:main',
            'territory_visualizer_node = fl_dag_eval.territory_visualizer_node:main',
        ],
    },
)

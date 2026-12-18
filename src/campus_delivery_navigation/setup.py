from glob import glob

from setuptools import find_packages, setup

package_name = 'campus_delivery_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/scenarios', glob('config/scenarios/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sevde-aykalayci',
    maintainer_email='sevde-aykalayci@todo.todo',
    description='Per-robot Nav2 stacks generated from one parameter template',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_obstacle_scan = campus_delivery_navigation.robot_obstacle_scan:main',
            'traffic_manager = campus_delivery_navigation.traffic_manager:main',
            'closure_manager = campus_delivery_navigation.closure_manager:main',
            'speed_zone_manager = campus_delivery_navigation.speed_zone_manager:main',
            'pedestrian_sim = campus_delivery_navigation.pedestrian_sim:main',
            'plan_executor = campus_delivery_navigation.plan_executor:main',
            'nav_metrics = campus_delivery_navigation.nav_metrics:main',
            'scenario_runner = campus_delivery_navigation.scenario_runner:main',
            'gate_clearer = campus_delivery_navigation.gate_clearer:main',
        ],
    },
)

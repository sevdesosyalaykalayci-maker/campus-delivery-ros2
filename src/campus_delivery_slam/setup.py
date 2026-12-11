from glob import glob

from setuptools import find_packages, setup

package_name = 'campus_delivery_slam'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/experiments', glob('config/experiments/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sevde-aykalayci',
    maintainer_email='sevde-aykalayci@todo.todo',
    description='Per-robot slam_toolbox and a known-pose occupancy grid merger',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'map_merger = campus_delivery_slam.map_merger:main',
            'robot_scan_filter = campus_delivery_slam.robot_scan_filter:main',
            'localization_error = campus_delivery_slam.localization_error:main',
            'mapping_tour = campus_delivery_slam.mapping_tour:main',
            'map_quality = campus_delivery_slam.map_quality:main',
            'make_tour = campus_delivery_slam.make_tour:main',
        ],
    },
)

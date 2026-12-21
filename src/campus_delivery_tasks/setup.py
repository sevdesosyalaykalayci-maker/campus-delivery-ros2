from setuptools import find_packages, setup

package_name = 'campus_delivery_tasks'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            ['config/fleet.yaml', 'config/mobile_depot.yaml', 'config/mobile_depot_dynamic.yaml',
             'config/three_stop_demo.yaml', 'config/mobile_depot_3tur.yaml',
             'config/mobile_depot_1tur.yaml']),
        ('share/' + package_name + '/launch', ['launch/mobile_depot.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sevde-aykalayci',
    maintainer_email='sevde-aykalayci@todo.todo',
    description='Task allocation and multi-stop route optimisation for the delivery fleet',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'fleet_manager = campus_delivery_tasks.fleet_manager:main',
            'demo_requests = campus_delivery_tasks.demo_requests:main',
            'mobile_depot_manager = campus_delivery_tasks.mobile_depot_manager:main',
            'three_stop_demo = campus_delivery_tasks.three_stop_demo:main',
            'plan_depot = campus_delivery_tasks.mobile_depot:main',
            'distance_matrix = campus_delivery_tasks.distance_matrix:main',
        ],
    },
)

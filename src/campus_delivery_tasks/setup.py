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
        ('share/' + package_name + '/config', ['config/fleet.yaml']),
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
        ],
    },
)

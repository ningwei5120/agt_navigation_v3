from setuptools import find_packages, setup

package_name = 'agt_fleet_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/fleet_robot.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AGT Dev',
    maintainer_email='dev@agt.local',
    description='ROS2-level simulated AGT robot for the fleet platform',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sim_robot = agt_fleet_sim.sim_robot:main',
        ],
    },
)

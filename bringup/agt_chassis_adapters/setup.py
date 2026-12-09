from glob import glob

from setuptools import find_packages, setup

package_name = 'agt_chassis_adapters'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/layouts', glob('config/layouts/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AGT',
    maintainer_email='contact@aldoubt.com',
    description='Unified chassis contract, per-chassis reference adapters and layout-driven static TF.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'chassis_tf_publisher = agt_chassis_adapters.chassis_tf_publisher:main',
        'bunker_chassis_adapter = agt_chassis_adapters.bunker_chassis_adapter:main',
    ]},
)

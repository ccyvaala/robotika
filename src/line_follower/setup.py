import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'line_follower'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ccyvaala',
    maintainer_email='ccyvaala@users.noreply.github.com',
    description='Paket simulasi dan kontrol PID line follower 5 sensor IR',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'track_generator = line_follower.track_generator:main',
            'ir_sensor_node = line_follower.ir_sensor_node:main',
            'line_detector = line_follower.line_detector:main',
            'pid_controller = line_follower.pid_controller:main',
            'line_sensor_serial = line_follower.line_sensor_serial:main',
        ],
    },
)

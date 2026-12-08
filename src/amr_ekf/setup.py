import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'amr_ekf'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Masimba',
    maintainer_email='Masimba249@gmail.com',
    description='Extended Kalman Filters for the UGV Beast fleet',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ekf_odom = amr_ekf.ekf_odom_node:main',
            'ekf_slam = amr_ekf.ekf_slam_node:main',
            'ekf_evaluator = amr_ekf.evaluator_node:main',
        ],
    },
)

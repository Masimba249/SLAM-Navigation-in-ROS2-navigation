from setuptools import find_packages, setup

package_name = 'amr_fleet'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Masimba',
    maintainer_email='Masimba249@gmail.com',
    description='Fleet map sharing for the UGV Beast fleet',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'map_merger = amr_fleet.map_merger:main',
        ],
    },
)

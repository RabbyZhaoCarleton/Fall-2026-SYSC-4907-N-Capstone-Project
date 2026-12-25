from glob import glob

from setuptools import find_packages, setup

package_name = 'sensor_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/docs', glob('docs/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rabbynun',
    maintainer_email='rabbynun@todo.todo',
    description='Calibration and acceptance tests for the robot\'s sensors (IMU so far).',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_calibrate = sensor_bringup.imu_calibrate:main',
            'imu_test = sensor_bringup.imu_test:main',
        ],
    },
)

from glob import glob

from setuptools import find_packages, setup

package_name = 'maze_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/docs', glob('docs/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rabbynun',
    maintainer_email='rabbynun@todo.todo',
    description='Classifies the objects by colour, shape and size with OpenCV (runs on the GCS).',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'object_classifier = maze_vision.classifier_node:main',
            'fake_camera = maze_vision.fake_camera_node:main',
            'capture = maze_vision.capture:main',
            'color_range = maze_vision.color_range:main',
            'evaluate = maze_vision.evaluate:main',
        ],
    },
)

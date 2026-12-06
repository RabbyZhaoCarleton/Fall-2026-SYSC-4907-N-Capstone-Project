import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'maze_gcs'


def web_files():
    """Install web/ keeping its folder structure (share/maze_gcs/web/...)."""
    out = []
    for root, _dirs, files in os.walk('web'):
        if files:
            out.append((os.path.join('share', package_name, root),
                        [os.path.join(root, f) for f in files]))
    return out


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
    ] + web_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SYSC 4907 N team',
    maintainer_email='todo@todo.todo',
    description='Ground control station web GUI for the maze robot.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gcs_web_server = maze_gcs.web_server_node:main',
            'gcs_test_publisher = maze_gcs.gcs_test_publisher_node:main',
        ],
    },
)

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'fp_robotika'


def package_files(directory):
    paths = []
    for (path, _, filenames) in os.walk(directory):
        for filename in filenames:
            if filename == '.gitkeep':
                continue
            file_path = os.path.join(path, filename)
            install_dir = os.path.join('share', package_name, path)
            paths.append((install_dir, [file_path]))
    return paths


data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
    (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml') + glob('maps/*.pgm')),
]
data_files.extend(package_files('models'))

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FP Robotika Team',
    maintainer_email='team@fp-robotika.local',
    description=(
        'Warehouse autonomous navigation and reactive obstacle avoidance for '
        'quadruped robot in ROS 2 Jazzy and Gazebo Harmonic.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'reactive_avoider_node = fp_robotika.reactive_avoider_node:main',
            'warehouse_mission_node = fp_robotika.warehouse_mission_node:main',
            'mezzanine_mapping_node = fp_robotika.mezzanine_mapping_node:main',
        ],
    },
)

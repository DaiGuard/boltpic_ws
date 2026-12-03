from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'bolt_picking_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (
            os.path.join('share', package_name, 'meshes'),
            glob('meshes/*.stl') + glob('meshes/*.dae'),
        ),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.config'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bolt_picking',
    maintainer_email='maintainer@example.com',
    description='オンハンドカメラ付き Dobot Magician の Gazebo シミュレーションパッケージ',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bolt_spawner = bolt_picking_sim.bolt_spawner_node:main',
            'dobot_sim_controller = bolt_picking_sim.dobot_sim_controller_node:main',
            'sim_video_recorder = bolt_picking_sim.sim_video_recorder_node:main',
        ],
    },
)

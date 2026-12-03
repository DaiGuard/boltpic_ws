from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'bolt_picking_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (
            os.path.join('share', package_name, 'models'),
            glob('models/*.pt') + glob('models/*.ts') + glob('models/.gitkeep'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bolt_picking',
    maintainer_email='maintainer@example.com',
    description='ボルトピッキングロボットのカメラ取得および画像認識パッケージ',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bolt_detector = bolt_picking_vision.bolt_detector_node:main',
            'bolt_pose_estimator = bolt_picking_vision.bolt_pose_estimator_node:main',
        ],
    },
)

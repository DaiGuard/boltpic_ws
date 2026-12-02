"""YOLO ボルト検出ノードを起動する Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """設定 YAML と上書き引数を用いて bolt_detector ノードを起動する."""
    vision_pkg_share = get_package_share_directory('bolt_picking_vision')
    default_params_file = os.path.join(vision_pkg_share, 'config', 'yolo_params.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='YOLO ボルト検出パラメータ YAML ファイルのパス',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='シミュレーション時刻 (/clock) を使用するか',
    )
    save_detection_image_arg = DeclareLaunchArgument(
        'save_detection_image',
        default_value='false',
        choices=['true', 'false'],
        description='検出結果画像をファイルへ保存するか',
    )
    save_image_path_arg = DeclareLaunchArgument(
        'save_image_path',
        default_value='',
        description='検出結果画像の保存先ファイルパス',
    )
    save_only_when_detected_arg = DeclareLaunchArgument(
        'save_only_when_detected',
        default_value='true',
        choices=['true', 'false'],
        description='ボルトを 1 件以上検出したフレームのみ保存するか',
    )

    bolt_detector_node = Node(
        package='bolt_picking_vision',
        executable='bolt_detector',
        name='bolt_detector',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'output.save_detection_image': ParameterValue(
                    LaunchConfiguration('save_detection_image'), value_type=bool
                ),
                'output.save_image_path': ParameterValue(
                    LaunchConfiguration('save_image_path'), value_type=str
                ),
                'output.save_only_when_detected': ParameterValue(
                    LaunchConfiguration('save_only_when_detected'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        save_detection_image_arg,
        save_image_path_arg,
        save_only_when_detected_arg,
        bolt_detector_node,
    ])

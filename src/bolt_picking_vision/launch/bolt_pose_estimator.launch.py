"""3 個の ArUco マーカによるボルト 3D 位置推定ノードを起動する Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """設定 YAML と上書き引数を用いて bolt_pose_estimator ノードを起動する."""
    vision_pkg_share = get_package_share_directory('bolt_picking_vision')
    default_params_file = os.path.join(
        vision_pkg_share, 'config', 'aruco_plane_params.yaml'
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='ArUco 3 点平面・座標変換パラメータ YAML ファイルのパス',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='シミュレーション時刻 (/clock) を使用するか',
    )
    save_debug_image_arg = DeclareLaunchArgument(
        'save_debug_image',
        default_value='false',
        choices=['true', 'false'],
        description='3D 位置推定デバッグ画像をファイルへ保存するか',
    )
    save_image_path_arg = DeclareLaunchArgument(
        'save_image_path',
        default_value='',
        description='デバッグ画像の保存先ファイルパス',
    )

    bolt_pose_estimator_node = Node(
        package='bolt_picking_vision',
        executable='bolt_pose_estimator',
        name='bolt_pose_estimator',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'output.save_debug_image': ParameterValue(
                    LaunchConfiguration('save_debug_image'), value_type=bool
                ),
                'output.save_image_path': ParameterValue(
                    LaunchConfiguration('save_image_path'), value_type=str
                ),
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        save_debug_image_arg,
        save_image_path_arg,
        bolt_pose_estimator_node,
    ])

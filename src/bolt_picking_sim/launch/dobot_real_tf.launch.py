"""実機 Dobot Magician とオンハンド RealSense D435 の TF を配信する Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """実機向け URDF (mimic 有効・RealSense ドライバ TF 接続) で robot_state_publisher を起動する."""
    sim_pkg_share = get_package_share_directory('bolt_picking_sim')
    default_xacro_path = os.path.join(
        sim_pkg_share, 'urdf', 'dobot_magician_camera.urdf.xacro'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='シミュレーション時刻 (/clock) を使用するかどうか',
    )
    prefix_arg = DeclareLaunchArgument(
        'prefix',
        default_value='magician',
        description='Dobot リンク・ジョイント名の接頭辞',
    )
    use_mimic_arg = DeclareLaunchArgument(
        'use_mimic',
        default_value='true',
        choices=['true', 'false'],
        description='平行リンク・グリッパ右爪に URDF mimic を付与するか（実機は true）',
    )
    use_realsense_driver_arg = DeclareLaunchArgument(
        'use_realsense_driver',
        default_value='true',
        choices=['true', 'false'],
        description='realsense2_camera の camera_link 以下 TF と接続するか（実機は true）',
    )
    camera_name_arg = DeclareLaunchArgument(
        'camera_name',
        default_value='camera',
        description='RealSense ドライバ側の camera_name（<camera_name>_link として接続）',
    )
    camera_x_arg = DeclareLaunchArgument(
        'camera_x_m',
        default_value='0.108',
        description='magician_link_4 基準のカメラ筐体前面中心 X 位置 [m]',
    )
    camera_y_arg = DeclareLaunchArgument(
        'camera_y_m',
        default_value='0.0',
        description='magician_link_4 基準のカメラ筐体前面中心 Y 位置 [m]',
    )
    camera_z_arg = DeclareLaunchArgument(
        'camera_z_m',
        default_value='-0.015',
        description='magician_link_4 基準のカメラ筐体前面中心 Z 位置 [m]',
    )
    camera_pitch_arg = DeclareLaunchArgument(
        'camera_pitch_rad',
        default_value='0.490',
        description='カメラ筐体のピッチ角 [rad]（真下から 2 指ハンド先端方向への傾き）',
    )
    camera_depth_offset_x_arg = DeclareLaunchArgument(
        'camera_depth_offset_x_m',
        default_value='0.0',
        description='カメラ筐体前面中心から D435 Depth/Left IR 原点までの X オフセット [m]',
    )
    camera_depth_offset_y_arg = DeclareLaunchArgument(
        'camera_depth_offset_y_m',
        default_value='0.0175',
        description='カメラ筐体前面中心から D435 Depth/Left IR 原点までの Y オフセット [m]',
    )
    camera_depth_offset_z_arg = DeclareLaunchArgument(
        'camera_depth_offset_z_m',
        default_value='0.0042',
        description='カメラ筐体前面中心から D435 Depth/Left IR 原点までの Z オフセット [m]',
    )

    robot_description = ParameterValue(
        Command([
            'xacro ',
            default_xacro_path,
            ' prefix:=',
            LaunchConfiguration('prefix'),
            ' use_mimic:=',
            LaunchConfiguration('use_mimic'),
            ' use_realsense_driver:=',
            LaunchConfiguration('use_realsense_driver'),
            ' camera_name:=',
            LaunchConfiguration('camera_name'),
            ' camera_x_m:=',
            LaunchConfiguration('camera_x_m'),
            ' camera_y_m:=',
            LaunchConfiguration('camera_y_m'),
            ' camera_z_m:=',
            LaunchConfiguration('camera_z_m'),
            ' camera_pitch_rad:=',
            LaunchConfiguration('camera_pitch_rad'),
            ' camera_depth_offset_x_m:=',
            LaunchConfiguration('camera_depth_offset_x_m'),
            ' camera_depth_offset_y_m:=',
            LaunchConfiguration('camera_depth_offset_y_m'),
            ' camera_depth_offset_z_m:=',
            LaunchConfiguration('camera_depth_offset_z_m'),
        ]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        }],
    )

    return LaunchDescription([
        use_sim_time_arg,
        prefix_arg,
        use_mimic_arg,
        use_realsense_driver_arg,
        camera_name_arg,
        camera_x_arg,
        camera_y_arg,
        camera_z_arg,
        camera_pitch_arg,
        camera_depth_offset_x_arg,
        camera_depth_offset_y_arg,
        camera_depth_offset_z_arg,
        robot_state_publisher_node,
    ])

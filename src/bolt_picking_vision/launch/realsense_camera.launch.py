"""RealSense D435 カメラを Gazebo と共通のトピック名で起動する Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    """実機 RealSense D435 公式ノードを /camera/color/* トピックで起動する."""
    vision_pkg_share = get_package_share_directory('bolt_picking_vision')
    realsense_pkg_share = get_package_share_directory('realsense2_camera')

    default_config_file = os.path.join(
        vision_pkg_share, 'config', 'realsense_d435.yaml'
    )
    rs_launch_path = os.path.join(
        realsense_pkg_share, 'launch', 'rs_launch.py'
    )

    # rs_launch.py が未対応引数を警告するため、公式の configurable_parameters と同名の引数を使用
    camera_namespace_arg = DeclareLaunchArgument(
        'camera_namespace',
        default_value='/',
        description='カメラノードの名前空間（/ と camera_name=camera で /camera/color/* に統一）',
    )
    camera_name_arg = DeclareLaunchArgument(
        'camera_name',
        default_value='camera',
        description='カメラノード名',
    )
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config_file,
        description='RealSense D435 パラメータ YAML ファイルのパス',
    )
    serial_no_arg = DeclareLaunchArgument(
        'serial_no',
        default_value="''",
        description='接続先 RealSense のシリアル番号（空文字で自動検出）',
    )
    usb_port_id_arg = DeclareLaunchArgument(
        'usb_port_id',
        default_value="''",
        description='接続先 USB ポート ID（空文字で自動検出）',
    )
    device_type_arg = DeclareLaunchArgument(
        'device_type',
        default_value="''",
        description='デバイス種別フィルタ（空文字で自動検出）',
    )
    initial_reset_arg = DeclareLaunchArgument(
        'initial_reset',
        default_value='false',
        choices=['true', 'false'],
        description='起動時に RealSense デバイスをハードウェアリセットするか',
    )
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='RealSense ノードのログレベル [debug|info|warn|error|fatal]',
    )

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch_path),
        launch_arguments={
            'camera_namespace': LaunchConfiguration('camera_namespace'),
            'camera_name': LaunchConfiguration('camera_name'),
            'config_file': LaunchConfiguration('config_file'),
            'serial_no': LaunchConfiguration('serial_no'),
            'usb_port_id': LaunchConfiguration('usb_port_id'),
            'device_type': LaunchConfiguration('device_type'),
            'initial_reset': LaunchConfiguration('initial_reset'),
            'log_level': LaunchConfiguration('log_level'),
        }.items(),
    )

    return LaunchDescription([
        camera_namespace_arg,
        camera_name_arg,
        config_file_arg,
        serial_no_arg,
        usb_port_id_arg,
        device_type_arg,
        initial_reset_arg,
        log_level_arg,
        realsense_launch,
    ])

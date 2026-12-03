"""ボルトピッキング制御ノードを起動する Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """設定 YAML と上書き引数を用いて bolt_picker ノードを起動する."""
    control_pkg_share = get_package_share_directory('bolt_picking_control')
    default_params_file = os.path.join(
        control_pkg_share, 'config', 'bolt_picker_params.yaml'
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='ピッキング制御パラメータ YAML ファイルのパス',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='シミュレーション時刻 (/clock) を使用するか',
    )
    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='true',
        choices=['true', 'false'],
        description='ノード起動後に自動で連続ピッキングを開始するか',
    )

    bolt_picker_node = Node(
        package='bolt_picking_control',
        executable='bolt_picker',
        name='bolt_picker',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'control.auto_start': ParameterValue(
                    LaunchConfiguration('auto_start'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        auto_start_arg,
        bolt_picker_node,
    ])

"""起動済みの Gazebo ワールドへボルトケースとランダムボルト 5 本をスポーンする Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """ボルトスポーンノード単体起動用の LaunchDescription を生成する."""
    sim_pkg_share = get_package_share_directory('bolt_picking_sim')
    default_spawner_config = os.path.join(
        sim_pkg_share, 'config', 'bolt_spawner.yaml'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        choices=['true', 'false'],
        description='シミュレーション時刻 (/clock) を使用するかどうか',
    )
    spawn_case_arg = DeclareLaunchArgument(
        'spawn_case',
        default_value='true',
        choices=['true', 'false'],
        description='転がり防止用ボルトケースも同時にスポーンするかどうか',
    )
    bolt_seed_arg = DeclareLaunchArgument(
        'bolt_seed',
        default_value='-1',
        description='ランダムボルト生成の乱数シード（-1 で毎回ランダム）',
    )
    keep_alive_arg = DeclareLaunchArgument(
        'keep_alive',
        default_value='true',
        choices=['true', 'false'],
        description='スポーン後に /respawn_bolts サービス待機のためノードを維持するか',
    )

    bolt_spawner_node = Node(
        package='bolt_picking_sim',
        executable='bolt_spawner',
        name='bolt_spawner',
        output='screen',
        parameters=[
            default_spawner_config,
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'spawn_case': ParameterValue(
                    LaunchConfiguration('spawn_case'), value_type=bool
                ),
                'random_seed': ParameterValue(
                    LaunchConfiguration('bolt_seed'), value_type=int
                ),
                'keep_alive': ParameterValue(
                    LaunchConfiguration('keep_alive'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        spawn_case_arg,
        bolt_seed_arg,
        keep_alive_arg,
        bolt_spawner_node,
    ])

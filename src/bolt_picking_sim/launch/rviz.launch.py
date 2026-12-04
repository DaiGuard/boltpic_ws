"""ボルトピッキングロボット用の RViz2 可視化を起動する Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """シミュレーション・実機・URDF 単体確認のすべてに対応した RViz2 LaunchDescription を生成する."""
    sim_pkg_share = get_package_share_directory('bolt_picking_sim')

    default_rviz_config = os.path.join(
        sim_pkg_share, 'rviz', 'bolt_picking.rviz'
    )
    default_xacro_path = os.path.join(
        sim_pkg_share, 'urdf', 'dobot_magician_camera.urdf.xacro'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='シミュレーション時刻 (/clock) を使用するかどうか',
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config,
        description='読み込む RViz2 設定ファイル (.rviz) のパス',
    )
    launch_robot_description_arg = DeclareLaunchArgument(
        'launch_robot_description',
        default_value='false',
        choices=['true', 'false'],
        description='オンハンドカメラ付き Dobot の robot_state_publisher も同時に起動するか',
    )
    use_joint_state_publisher_gui_arg = DeclareLaunchArgument(
        'use_joint_state_publisher_gui',
        default_value='false',
        choices=['true', 'false'],
        description='URDF 単体確認用に joint_state_publisher_gui を起動するか',
    )
    use_mimic_arg = DeclareLaunchArgument(
        'use_mimic',
        default_value='false',
        choices=['true', 'false'],
        description='robot_description 展開時に URDF mimic を有効化するか（実機向けは true）',
    )
    use_realsense_driver_arg = DeclareLaunchArgument(
        'use_realsense_driver',
        default_value='false',
        choices=['true', 'false'],
        description='実機 RealSense ドライバの TF と接続する URDF に切り替えるか',
    )

    robot_description = ParameterValue(
        Command([
            'xacro ',
            default_xacro_path,
            ' use_mimic:=',
            LaunchConfiguration('use_mimic'),
            ' use_realsense_driver:=',
            LaunchConfiguration('use_realsense_driver'),
        ]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_robot_description')),
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        }],
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_joint_state_publisher_gui')),
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        }],
    )

    return LaunchDescription([
        use_sim_time_arg,
        rviz_config_arg,
        launch_robot_description_arg,
        use_joint_state_publisher_gui_arg,
        use_mimic_arg,
        use_realsense_driver_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node,
    ])

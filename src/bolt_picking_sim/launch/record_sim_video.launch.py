"""Gazebo シミュレーションの俯瞰カメラ映像を一定時間 MP4 録画する Launch ファイル."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """録画専用 Gazebo-ROS ブリッジと sim_video_recorder ノードを起動する."""
    sim_pkg_share = get_package_share_directory('bolt_picking_sim')
    default_params_file = os.path.join(
        sim_pkg_share, 'config', 'sim_video_recorder.yaml'
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='動画録画ノード設定 YAML ファイルのパス',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        choices=['true', 'false'],
        description='シミュレーション時刻 (/clock) を使用するか',
    )
    output_path_arg = DeclareLaunchArgument(
        'output_path',
        default_value='outputs/gazebo_bolt_picking_30s.mp4',
        description='出力する MP4 動画ファイルのパス',
    )
    duration_s_arg = DeclareLaunchArgument(
        'duration_s',
        default_value='30.0',
        description='録画時間 [s]',
    )
    trigger_mode_arg = DeclareLaunchArgument(
        'trigger_mode',
        default_value='picker_start',
        choices=['picker_start', 'immediate'],
        description='録画開始タイミング (picker_start: ピッキング開始時 / immediate: 映像受信直後)',
    )
    duration_mode_arg = DeclareLaunchArgument(
        'duration_mode',
        default_value='sim_time',
        choices=['sim_time', 'wall_time'],
        description='録画時間の計測基準 (sim_time: シミュレーション時刻 / wall_time: 実時間)',
    )
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic',
        default_value='/sim/overview_camera/image_raw',
        description='俯瞰カメラ画像の Gazebo / ROS トピック名',
    )
    camera_fps_arg = DeclareLaunchArgument(
        'camera_fps',
        default_value='30.0',
        description='俯瞰カメラおよび出力動画のフレームレート [fps]',
    )
    spawn_camera_arg = DeclareLaunchArgument(
        'spawn_camera',
        default_value='true',
        choices=['true', 'false'],
        description='録画ノード起動時に俯瞰カメラモデルを自動スポーンするか',
    )
    cleanup_camera_on_exit_arg = DeclareLaunchArgument(
        'cleanup_camera_on_exit',
        default_value='true',
        choices=['true', 'false'],
        description='録画終了時にスポーンした俯瞰カメラモデルを削除するか',
    )
    shutdown_on_complete_arg = DeclareLaunchArgument(
        'shutdown_on_complete',
        default_value='true',
        choices=['true', 'false'],
        description='録画ノード終了時にブリッジを含む Launch 全体を終了するか',
    )

    sim_video_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='sim_video_bridge',
        output='screen',
        arguments=[
            [LaunchConfiguration('camera_topic'), '@sensor_msgs/msg/Image[gz.msgs.Image'],
        ],
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool
            ),
        }],
    )

    sim_video_recorder_node = Node(
        package='bolt_picking_sim',
        executable='sim_video_recorder',
        name='sim_video_recorder',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'spawn_camera': ParameterValue(
                    LaunchConfiguration('spawn_camera'), value_type=bool
                ),
                'cleanup_camera_on_exit': ParameterValue(
                    LaunchConfiguration('cleanup_camera_on_exit'), value_type=bool
                ),
                'camera.topic': ParameterValue(
                    LaunchConfiguration('camera_topic'), value_type=str
                ),
                'camera.fps': ParameterValue(
                    LaunchConfiguration('camera_fps'), value_type=float
                ),
                'recording.output_path': ParameterValue(
                    LaunchConfiguration('output_path'), value_type=str
                ),
                'recording.duration_s': ParameterValue(
                    LaunchConfiguration('duration_s'), value_type=float
                ),
                'recording.trigger_mode': ParameterValue(
                    LaunchConfiguration('trigger_mode'), value_type=str
                ),
                'recording.duration_mode': ParameterValue(
                    LaunchConfiguration('duration_mode'), value_type=str
                ),
            },
        ],
    )

    shutdown_on_recorder_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=sim_video_recorder_node,
            on_exit=[Shutdown(reason='sim_video_recorder の録画処理が終了しました')],
        ),
        condition=IfCondition(LaunchConfiguration('shutdown_on_complete')),
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        output_path_arg,
        duration_s_arg,
        trigger_mode_arg,
        duration_mode_arg,
        camera_topic_arg,
        camera_fps_arg,
        spawn_camera_arg,
        cleanup_camera_on_exit_arg,
        shutdown_on_complete_arg,
        sim_video_bridge_node,
        sim_video_recorder_node,
        shutdown_on_recorder_exit,
    ])

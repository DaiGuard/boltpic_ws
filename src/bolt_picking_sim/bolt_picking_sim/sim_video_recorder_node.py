"""Gazebo 俯瞰カメラ映像を一定時間 MP4 録画して自動終了する ROS 2 ノード."""

import subprocess
import threading
import time

from bolt_picking_sim.sim_video_recorder_utils import (
    compute_cfr_frame_repeats,
    compute_frame_timestamp_s,
    decode_ros_image_to_bgr,
    generate_overview_camera_sdf,
    is_recording_complete,
    OverviewCameraConfig,
    RecordingConfig,
    resolve_output_video_path,
    should_start_recording_on_status,
    validate_camera_config,
    validate_recording_config,
    VideoFileWriter,
)
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import String


class SimVideoRecorderNode(Node):
    """Gazebo 俯瞰カメラをスポーンし、指定秒数 MP4 録画して自動終了するノード."""

    def __init__(self) -> None:
        """パラメータ読み込み・購読設定・内部状態を初期化する."""
        super().__init__('sim_video_recorder')
        self._declare_parameters()
        self._load_parameters()

        self._lock = threading.Lock()
        self._clock_received_event = threading.Event()
        self._finished_event = threading.Event()
        self._finalized = False

        self._camera_spawned_by_self = False
        self._first_frame_received = False
        self._trigger_activated = self._rec_cfg.trigger_mode == 'immediate'
        self._recording_started = False
        self._record_start_time_s: float | None = None
        self._last_frame_time_s: float | None = None
        self._record_start_wall_s: float | None = None
        self._received_frame_count = 0
        self._written_frame_count = 0
        self._last_bgr_frame: np.ndarray | None = None
        self._target_total_frames = max(
            1, int(round(self._rec_cfg.duration_s * self._cam_cfg.fps))
        )
        self._last_progress_log_s = 0.0
        self._writer: VideoFileWriter | None = None
        self._wait_start_wall_s = time.monotonic()
        self._trigger_wait_start_wall_s: float | None = None

        clock_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._clock_sub = self.create_subscription(Clock, '/clock', self._on_clock, clock_qos)

        image_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._image_sub = self.create_subscription(
            Image,
            self._cam_cfg.topic,
            self._on_image,
            image_qos,
        )

        self._status_sub = None
        if self._rec_cfg.trigger_mode == 'picker_start':
            self._status_sub = self.create_subscription(
                String,
                self._picker_status_topic,
                self._on_picker_status,
                10,
            )

        self._watchdog_timer = self.create_timer(0.2, self._on_watchdog_timer)

        self.get_logger().info(
            'Gazebo 録画ノードを初期化しました '
            f'(output={self._output_path}, duration={self._rec_cfg.duration_s:.1f}s, '
            f'trigger={self._rec_cfg.trigger_mode}, mode={self._rec_cfg.duration_mode}, '
            f'topic={self._cam_cfg.topic})'
        )

    @property
    def is_finished(self) -> bool:
        """録画完了または異常終了によりノード終了すべきかを返す."""
        return self._finished_event.is_set()

    def _declare_parameters(self) -> None:
        """ROS パラメータのデフォルト値を宣言する."""
        self.declare_parameter('world_name', 'bolt_picking_world')
        self.declare_parameter('spawn_camera', True)
        self.declare_parameter('cleanup_camera_on_exit', True)
        self.declare_parameter('wait_for_sim_timeout_s', 20.0)
        self.declare_parameter('spawn_cmd_timeout_s', 15.0)
        self.declare_parameter('spawn_retry_count', 3)
        self.declare_parameter('spawn_retry_interval_s', 1.0)

        self.declare_parameter('camera.model_name', 'sim_overview_camera')
        self.declare_parameter('camera.topic', '/sim/overview_camera/image_raw')
        self.declare_parameter('camera.pose_x_m', 0.60)
        self.declare_parameter('camera.pose_y_m', -0.42)
        self.declare_parameter('camera.pose_z_m', 0.42)
        self.declare_parameter('camera.pose_roll_rad', 0.0)
        self.declare_parameter('camera.pose_pitch_rad', 0.426)
        self.declare_parameter('camera.pose_yaw_rad', 2.453)
        self.declare_parameter('camera.width_px', 960)
        self.declare_parameter('camera.height_px', 720)
        self.declare_parameter('camera.fps', 30.0)
        self.declare_parameter('camera.horizontal_fov_rad', 1.0472)
        self.declare_parameter('camera.near_clip_m', 0.05)
        self.declare_parameter('camera.far_clip_m', 10.0)

        self.declare_parameter('recording.output_path', 'outputs/gazebo_bolt_picking_30s.mp4')
        self.declare_parameter('recording.duration_s', 30.0)
        self.declare_parameter('recording.trigger_mode', 'picker_start')
        self.declare_parameter('recording.duration_mode', 'sim_time')
        self.declare_parameter('recording.encoder', 'auto')
        self.declare_parameter('recording.first_frame_timeout_s', 30.0)
        self.declare_parameter('recording.trigger_timeout_s', 120.0)

        self.declare_parameter('picker.status_topic', '/bolt_picker/status')

    def _load_parameters(self) -> None:
        """宣言済み ROS パラメータを読み込み妥当性を検証する."""
        self._world_name = str(self.get_parameter('world_name').value)
        self._spawn_camera_enabled = bool(self.get_parameter('spawn_camera').value)
        self._cleanup_camera_on_exit = bool(self.get_parameter('cleanup_camera_on_exit').value)
        self._wait_for_sim_timeout_s = float(self.get_parameter('wait_for_sim_timeout_s').value)
        self._spawn_cmd_timeout_s = float(self.get_parameter('spawn_cmd_timeout_s').value)
        self._spawn_retry_count = int(self.get_parameter('spawn_retry_count').value)
        self._spawn_retry_interval_s = float(self.get_parameter('spawn_retry_interval_s').value)
        self._picker_status_topic = str(self.get_parameter('picker.status_topic').value)

        self._cam_cfg = OverviewCameraConfig(
            model_name=str(self.get_parameter('camera.model_name').value),
            topic=str(self.get_parameter('camera.topic').value),
            pose_x_m=float(self.get_parameter('camera.pose_x_m').value),
            pose_y_m=float(self.get_parameter('camera.pose_y_m').value),
            pose_z_m=float(self.get_parameter('camera.pose_z_m').value),
            pose_roll_rad=float(self.get_parameter('camera.pose_roll_rad').value),
            pose_pitch_rad=float(self.get_parameter('camera.pose_pitch_rad').value),
            pose_yaw_rad=float(self.get_parameter('camera.pose_yaw_rad').value),
            width_px=int(self.get_parameter('camera.width_px').value),
            height_px=int(self.get_parameter('camera.height_px').value),
            fps=float(self.get_parameter('camera.fps').value),
            horizontal_fov_rad=float(self.get_parameter('camera.horizontal_fov_rad').value),
            near_clip_m=float(self.get_parameter('camera.near_clip_m').value),
            far_clip_m=float(self.get_parameter('camera.far_clip_m').value),
        )
        validate_camera_config(self._cam_cfg)

        self._rec_cfg = RecordingConfig(
            output_path=str(self.get_parameter('recording.output_path').value),
            duration_s=float(self.get_parameter('recording.duration_s').value),
            trigger_mode=str(self.get_parameter('recording.trigger_mode').value),
            duration_mode=str(self.get_parameter('recording.duration_mode').value),
            encoder=str(self.get_parameter('recording.encoder').value),
            first_frame_timeout_s=float(
                self.get_parameter('recording.first_frame_timeout_s').value
            ),
            trigger_timeout_s=float(self.get_parameter('recording.trigger_timeout_s').value),
        )
        validate_recording_config(self._rec_cfg)
        self._output_path = resolve_output_video_path(self._rec_cfg.output_path)

    def _on_clock(self, msg: Clock) -> None:
        """Gazebo の /clock 受信を記録する."""
        del msg
        self._clock_received_event.set()

    def _wait_for_simulation_ready(self) -> bool:
        """Gazebo シミュレーションの起動完了（/clock 配信開始）を待機する."""
        if self._clock_received_event.is_set():
            return True
        self.get_logger().info('Gazebo シミュレーションの起動完了（/clock）を待機しています...')
        deadline = time.monotonic() + self._wait_for_sim_timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._clock_received_event.is_set():
                return True
        self.get_logger().warn(
            f'{self._wait_for_sim_timeout_s:.1f} 秒以内に /clock を受信できませんでした。'
            'そのまま俯瞰カメラのスポーンを試行します。'
        )
        return False

    def _remove_gz_entity(self, entity_name: str, quiet: bool = False) -> bool:
        """Gazebo ワールドから指定名のモデルを削除する."""
        cmd = [
            'gz',
            'service',
            '-s',
            f'/world/{self._world_name}/remove',
            '--reqtype',
            'gz.msgs.Entity',
            '--reptype',
            'gz.msgs.Boolean',
            '--timeout',
            str(int(self._spawn_cmd_timeout_s * 1000)),
            '--req',
            f'name: "{entity_name}" type: MODEL',
        ]
        try:
            result = subprocess.run(
                cmd,
                check=False,
                capture_output=True,
                text=True,
                timeout=self._spawn_cmd_timeout_s,
            )
            return result.returncode == 0
        except (FileNotFoundError, subprocess.TimeoutExpired) as exc:
            if not quiet:
                self.get_logger().warn(f'{entity_name} の削除に失敗しました: {exc}')
            return False

    def _spawn_overview_camera(self) -> bool:
        """俯瞰カメラ SDF を生成し ros_gz_sim create で Gazebo へスポーンする."""
        sdf_xml = generate_overview_camera_sdf(self._cam_cfg)
        # 過去実行の同名モデルが残っている場合に備えて静かに削除を試行する
        self._remove_gz_entity(self._cam_cfg.model_name, quiet=True)

        cmd = [
            'ros2',
            'run',
            'ros_gz_sim',
            'create',
            '-world',
            self._world_name,
            '-name',
            self._cam_cfg.model_name,
            '-string',
            sdf_xml,
            '-x',
            '0.0',
            '-y',
            '0.0',
            '-z',
            '0.0',
        ]
        for attempt in range(1, max(1, self._spawn_retry_count) + 1):
            try:
                result = subprocess.run(
                    cmd,
                    check=False,
                    capture_output=True,
                    text=True,
                    timeout=self._spawn_cmd_timeout_s,
                )
            except (FileNotFoundError, subprocess.TimeoutExpired) as exc:
                self.get_logger().error(
                    f'俯瞰カメラ {self._cam_cfg.model_name} のスポーンでエラー '
                    f'(試行 {attempt}/{self._spawn_retry_count}): {exc}'
                )
            else:
                if result.returncode == 0:
                    self._camera_spawned_by_self = True
                    self.get_logger().info(
                        f'俯瞰カメラ {self._cam_cfg.model_name} をスポーンしました '
                        f'(pose=({self._cam_cfg.pose_x_m:.2f}, {self._cam_cfg.pose_y_m:.2f}, '
                        f'{self._cam_cfg.pose_z_m:.2f}), {self._cam_cfg.width_px}x'
                        f'{self._cam_cfg.height_px}@{self._cam_cfg.fps:.0f}fps)'
                    )
                    return True
                err_msg = (result.stderr or result.stdout).strip()
                self.get_logger().warn(
                    f'俯瞰カメラ {self._cam_cfg.model_name} のスポーンに失敗しました '
                    f'(試行 {attempt}/{self._spawn_retry_count}): {err_msg}'
                )
            if attempt < self._spawn_retry_count:
                time.sleep(self._spawn_retry_interval_s)
        return False

    def prepare_camera(self) -> bool:
        """必要に応じてシミュレーション起動待機と俯瞰カメラのスポーンを行う."""
        if self._spawn_camera_enabled:
            self._wait_for_simulation_ready()
            ok = self._spawn_overview_camera()
            if not ok:
                self.get_logger().error('俯瞰カメラのスポーンに失敗したため録画を中止します。')
                self._finished_event.set()
                return False

        self._wait_start_wall_s = time.monotonic()
        if self._rec_cfg.trigger_mode == 'picker_start':
            self.get_logger().info(
                f'俯瞰カメラ映像と {self._picker_status_topic} のピッキング開始を待機しています...'
            )
        else:
            self.get_logger().info('俯瞰カメラ映像の受信を待機しています（受信直後から録画開始）...')
        return True

    def _on_picker_status(self, msg: String) -> None:
        """ピッキング制御のステータス変化を監視し、開始で録画トリガーを有効化する."""
        with self._lock:
            if self._finished_event.is_set() or self._trigger_activated:
                return
            if should_start_recording_on_status(msg.data):
                self._trigger_activated = True
                self.get_logger().info(
                    f'ピッキング開始を検知しました (status="{msg.data}")。'
                    f'{self._rec_cfg.duration_s:.1f} 秒間の録画を開始します。'
                )

    def _on_image(self, msg: Image) -> None:
        """俯瞰カメラ画像を受信し、録画中であれば動画ファイルへ書き込む."""
        wall_now_s = time.monotonic()
        with self._lock:
            if self._finished_event.is_set():
                return

            if not self._first_frame_received:
                self._first_frame_received = True
                self._trigger_wait_start_wall_s = wall_now_s
                self.get_logger().info(
                    f'俯瞰カメラの初回フレームを受信しました '
                    f'({msg.width}x{msg.height}, encoding={msg.encoding})'
                )

            if not self._trigger_activated:
                return

            try:
                frame_bgr = decode_ros_image_to_bgr(
                    data=msg.data,
                    width_px=int(msg.width),
                    height_px=int(msg.height),
                    step=int(msg.step),
                    encoding=str(msg.encoding),
                )
            except ValueError as exc:
                self.get_logger().error(f'画像デコードに失敗しました: {exc}')
                return

            frame_time_s = compute_frame_timestamp_s(
                duration_mode=self._rec_cfg.duration_mode,
                stamp_sec=int(msg.header.stamp.sec),
                stamp_nanosec=int(msg.header.stamp.nanosec),
                wall_time_s=wall_now_s,
            )

            if not self._recording_started:
                try:
                    self._writer = VideoFileWriter(
                        output_path=self._output_path,
                        width_px=int(msg.width),
                        height_px=int(msg.height),
                        fps=self._cam_cfg.fps,
                        encoder_mode=self._rec_cfg.encoder,
                    )
                except RuntimeError as exc:
                    self.get_logger().error(f'動画ライターの初期化に失敗しました: {exc}')
                    self._finished_event.set()
                    return
                self._recording_started = True
                self._record_start_time_s = frame_time_s
                self._record_start_wall_s = wall_now_s
                self._last_progress_log_s = 0.0
                self.get_logger().info(
                    f'動画録画を開始しました -> {self._output_path} '
                    f'(encoder={self._writer.backend_name}, '
                    f'target={self._rec_cfg.duration_s:.1f}s [{self._rec_cfg.duration_mode}])'
                )

            assert self._record_start_time_s is not None
            elapsed_s = max(0.0, frame_time_s - self._record_start_time_s)
            pad_prev_count, write_current = compute_cfr_frame_repeats(
                elapsed_s=elapsed_s,
                fps=self._cam_cfg.fps,
                written_frames=self._written_frame_count,
                max_frames=self._target_total_frames,
            )

            try:
                if self._writer is not None:
                    if pad_prev_count > 0 and self._last_bgr_frame is not None:
                        for _ in range(pad_prev_count):
                            self._writer.write(self._last_bgr_frame)
                        self._written_frame_count += pad_prev_count
                    if write_current:
                        self._writer.write(frame_bgr)
                        self._written_frame_count += 1
            except RuntimeError as exc:
                self.get_logger().error(f'動画フレーム書き込み中にエラーが発生しました: {exc}')
                self._finished_event.set()
                return

            self._received_frame_count += 1
            self._last_bgr_frame = frame_bgr
            self._last_frame_time_s = frame_time_s
            if elapsed_s - self._last_progress_log_s >= 5.0:
                self._last_progress_log_s = elapsed_s
                self.get_logger().info(
                    f'録画中: {elapsed_s:.1f} / {self._rec_cfg.duration_s:.1f} 秒 '
                    f'(rx={self._received_frame_count}, written={self._written_frame_count})'
                )

            if is_recording_complete(
                start_time_s=self._record_start_time_s,
                current_time_s=frame_time_s,
                duration_s=self._rec_cfg.duration_s,
            ) or self._written_frame_count >= self._target_total_frames:
                self.get_logger().info(
                    f'指定録画時間 ({self._rec_cfg.duration_s:.1f} 秒) に到達しました '
                    f'(elapsed={elapsed_s:.2f}s, rx={self._received_frame_count}, '
                    f'written={self._written_frame_count})。保存を完了します。'
                )
                self._finished_event.set()

    def _on_watchdog_timer(self) -> None:
        """フレーム未受信・トリガー未発火・実時間上限のタイムアウトを監視する."""
        wall_now_s = time.monotonic()
        with self._lock:
            if self._finished_event.is_set():
                return

            if not self._first_frame_received:
                if (wall_now_s - self._wait_start_wall_s) >= self._rec_cfg.first_frame_timeout_s:
                    self.get_logger().error(
                        f'{self._rec_cfg.first_frame_timeout_s:.1f} 秒以内に '
                        f'{self._cam_cfg.topic} から画像を受信できませんでした。録画を中止します。'
                    )
                    self._finished_event.set()
                return

            if not self._trigger_activated:
                if (
                    self._rec_cfg.trigger_timeout_s > 0.0
                    and self._trigger_wait_start_wall_s is not None
                    and (wall_now_s - self._trigger_wait_start_wall_s)
                    >= self._rec_cfg.trigger_timeout_s
                ):
                    self.get_logger().warn(
                        f'{self._rec_cfg.trigger_timeout_s:.1f} 秒以内にピッキング開始を'
                        '検知できなかったため録画待機を終了します。'
                    )
                    self._finished_event.set()
                return

            if (
                self._recording_started
                and self._rec_cfg.duration_mode == 'wall_time'
                and self._record_start_wall_s is not None
                and is_recording_complete(
                    start_time_s=self._record_start_wall_s,
                    current_time_s=wall_now_s,
                    duration_s=self._rec_cfg.duration_s,
                )
            ):
                elapsed_s = wall_now_s - self._record_start_wall_s
                # 終了直前のフレーム到着間隔分を最終フレームで補間して等倍速の長さを維持する
                if self._writer is not None and self._last_bgr_frame is not None:
                    remaining = max(0, self._target_total_frames - self._written_frame_count)
                    try:
                        for _ in range(remaining):
                            self._writer.write(self._last_bgr_frame)
                        self._written_frame_count += remaining
                    except RuntimeError as exc:
                        self.get_logger().error(f'最終フレーム補間中にエラーが発生しました: {exc}')
                self.get_logger().info(
                    f'実時間 {self._rec_cfg.duration_s:.1f} 秒に到達しました '
                    f'(elapsed={elapsed_s:.2f}s, rx={self._received_frame_count}, '
                    f'written={self._written_frame_count})。保存を完了します。'
                )
                self._finished_event.set()

    def finalize(self) -> None:
        """動画ファイルを安全にクローズし、必要なら俯瞰カメラモデルを削除する."""
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
            writer = self._writer
            self._writer = None
            received_count = self._received_frame_count
            written_count = self._written_frame_count
            start_s = self._record_start_time_s
            last_s = self._last_frame_time_s
            spawned_by_self = self._camera_spawned_by_self

        if writer is not None:
            err_msg = writer.close()
            if err_msg is not None:
                self.get_logger().error(f'動画ファイルのクローズ時にエラー: {err_msg}')
            else:
                recorded_s = (
                    max(0.0, last_s - start_s)
                    if (start_s is not None and last_s is not None)
                    else 0.0
                )
                video_s = float(written_count) / self._cam_cfg.fps
                self.get_logger().info(
                    f'動画を保存しました: {self._output_path} '
                    f'(rx={received_count}, written={written_count}, '
                    f'video_duration={video_s:.2f}s, sim_elapsed={recorded_s:.2f}s)'
                )

        if spawned_by_self and self._cleanup_camera_on_exit:
            removed = self._remove_gz_entity(self._cam_cfg.model_name, quiet=False)
            if removed:
                self.get_logger().info(
                    f'俯瞰カメラ {self._cam_cfg.model_name} をワールドから削除しました。'
                )


def main(args: list[str] | None = None) -> None:
    """録画ノードを起動し、録画完了または割り込みまで実行する."""
    rclpy.init(args=args)
    node = SimVideoRecorderNode()
    try:
        if node.prepare_camera():
            while rclpy.ok() and not node.is_finished:
                rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info('割り込みを受信しました。現在までの映像を保存して終了します。')
    finally:
        node.finalize()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

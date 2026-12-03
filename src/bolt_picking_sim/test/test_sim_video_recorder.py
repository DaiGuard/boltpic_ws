"""Gazebo 俯瞰カメラ 30 秒動画録画ロジックおよび設定の単体テスト."""

from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

from bolt_picking_sim.sim_video_recorder_utils import (
    build_ffmpeg_command,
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
import cv2
import numpy as np
import pytest
import yaml


def test_generate_overview_camera_sdf_is_well_formed() -> None:
    """生成される俯瞰カメラ SDF が静的・非可視・干渉なしで有効であることを検証する."""
    cfg = OverviewCameraConfig(
        model_name='sim_overview_camera',
        topic='/sim/overview_camera/image_raw',
        pose_x_m=0.60,
        pose_y_m=-0.42,
        pose_z_m=0.42,
        pose_roll_rad=0.0,
        pose_pitch_rad=0.426,
        pose_yaw_rad=2.453,
        width_px=960,
        height_px=720,
        fps=30.0,
    )
    sdf_xml = generate_overview_camera_sdf(cfg)
    root = ET.fromstring(sdf_xml)
    assert root.tag == 'sdf'

    model = root.find('model')
    assert model is not None
    assert model.attrib.get('name') == 'sim_overview_camera'
    assert model.findtext('static') == 'true'

    link = model.find('link')
    assert link is not None
    pose_vals = [float(v) for v in (link.findtext('pose') or '').split()]
    assert pose_vals == pytest.approx([0.60, -0.42, 0.42, 0.0, 0.426, 2.453], abs=1e-6)
    assert link.findall('visual') == []
    assert link.findall('collision') == []

    sensor = link.find('sensor')
    assert sensor is not None
    assert sensor.attrib.get('type') == 'camera'
    assert sensor.findtext('always_on') == 'true'
    assert sensor.findtext('visualize') == 'false'
    assert sensor.findtext('topic') == '/sim/overview_camera/image_raw'
    assert float(sensor.findtext('update_rate') or '0') == pytest.approx(30.0)
    assert int(sensor.findtext('./camera/image/width') or '0') == 960
    assert int(sensor.findtext('./camera/image/height') or '0') == 720
    assert sensor.findtext('./camera/image/format') == 'R8G8B8'


def test_validate_camera_and_recording_configs_reject_invalid_values() -> None:
    """不正なカメラ設定および録画設定に対して ValueError が送出されることを検証する."""
    with pytest.raises(ValueError):
        validate_camera_config(OverviewCameraConfig(width_px=0))
    with pytest.raises(ValueError):
        validate_camera_config(OverviewCameraConfig(fps=-5.0))
    with pytest.raises(ValueError):
        validate_camera_config(OverviewCameraConfig(horizontal_fov_rad=4.0))
    with pytest.raises(ValueError):
        validate_camera_config(OverviewCameraConfig(near_clip_m=1.0, far_clip_m=0.5))

    with pytest.raises(ValueError):
        validate_recording_config(RecordingConfig(output_path='   '))
    with pytest.raises(ValueError):
        validate_recording_config(RecordingConfig(duration_s=0.0))
    with pytest.raises(ValueError):
        validate_recording_config(RecordingConfig(trigger_mode='unknown'))
    with pytest.raises(ValueError):
        validate_recording_config(RecordingConfig(duration_mode='invalid'))
    with pytest.raises(ValueError):
        validate_recording_config(RecordingConfig(encoder='vp9'))


def test_should_start_recording_on_status() -> None:
    """ピッキング制御の稼働ステータス遷移のみ録画トリガーになることを検証する."""
    for inactive in ('', 'IDLE', ' idle ', 'STOPPED', 'COMPLETED: picked=5', 'ERROR: timeout'):
        assert should_start_recording_on_status(inactive) is False

    for active in (
        'WAITING_FOR_SERVERS',
        'MOVING_TO_CAPTURE',
        'WAITING_FOR_BOLT',
        'EXECUTING:approach_above_bolt',
    ):
        assert should_start_recording_on_status(active) is True


def test_compute_frame_timestamp_and_recording_completion() -> None:
    """時刻モード別の時刻計算と 30 秒完了判定を検証する."""
    assert compute_frame_timestamp_s('sim_time', 12, 500_000_000, 99.0) == pytest.approx(12.5)
    # stamp が 0 の場合は wall_time へフォールバックする
    assert compute_frame_timestamp_s('sim_time', 0, 0, 42.25) == pytest.approx(42.25)
    assert compute_frame_timestamp_s('wall_time', 12, 500_000_000, 99.0) == pytest.approx(99.0)

    assert is_recording_complete(10.0, 39.99, 30.0) is False
    assert is_recording_complete(10.0, 40.00, 30.0) is True
    assert is_recording_complete(10.0, 40.50, 30.0) is True

    with pytest.raises(ValueError):
        is_recording_complete(0.0, 1.0, 0.0)


def test_compute_cfr_frame_repeats_keeps_realtime_duration() -> None:
    """低フレームレート時でも定フレームレート補間で正確な再生時間を維持できることを検証する."""
    fps = 30.0
    max_frames = 90  # 3.0 秒分
    written = 0

    # 5 fps 相当（0.2 秒間隔）で 3.0 秒まで受信したケースを模擬
    for step in range(16):
        elapsed_s = step * 0.2
        pad_prev, write_cur = compute_cfr_frame_repeats(elapsed_s, fps, written, max_frames)
        written += pad_prev + (1 if write_cur else 0)

    assert written == max_frames

    # 上限到達後は追加書き込みしないこと
    assert compute_cfr_frame_repeats(3.5, fps, written, max_frames) == (0, False)

    # 同一時刻スロットへの過剰配信は間引かれること
    assert compute_cfr_frame_repeats(0.01, fps, 1, max_frames) == (0, False)


def test_decode_ros_image_to_bgr_supports_encodings_and_stride() -> None:
    """各画像エンコーディングおよび行パディング付き画像の変換を検証する."""
    rgb = np.array(
        [
            [[10, 20, 30], [40, 50, 60]],
            [[70, 80, 90], [100, 110, 120]],
        ],
        dtype=np.uint8,
    )
    # 1 行あたり 2px * 3ch = 6 bytes に 2 bytes パディングを付加 (step=8)
    padded_rows = np.hstack([rgb.reshape(2, 6), np.zeros((2, 2), dtype=np.uint8)])
    bgr = decode_ros_image_to_bgr(padded_rows.tobytes(), 2, 2, 8, 'rgb8')
    assert bgr.shape == (2, 2, 3)
    assert bgr[0, 0].tolist() == [30, 20, 10]
    assert bgr[1, 1].tolist() == [120, 110, 100]

    bgr_direct = decode_ros_image_to_bgr(rgb.tobytes(), 2, 2, 6, 'bgr8')
    assert bgr_direct[0, 0].tolist() == [10, 20, 30]

    rgba = np.array([[[11, 22, 33, 255]]], dtype=np.uint8)
    bgr_from_rgba = decode_ros_image_to_bgr(rgba.tobytes(), 1, 1, 4, 'rgba8')
    assert bgr_from_rgba[0, 0].tolist() == [33, 22, 11]

    bgra = np.array([[[33, 22, 11, 255]]], dtype=np.uint8)
    bgr_from_bgra = decode_ros_image_to_bgr(bgra.tobytes(), 1, 1, 4, 'bgra8')
    assert bgr_from_bgra[0, 0].tolist() == [33, 22, 11]

    mono = np.array([[128]], dtype=np.uint8)
    bgr_from_mono = decode_ros_image_to_bgr(mono.tobytes(), 1, 1, 1, 'mono8')
    assert bgr_from_mono[0, 0].tolist() == [128, 128, 128]

    with pytest.raises(ValueError):
        decode_ros_image_to_bgr(b'\x00\x01', 2, 2, 6, 'rgb8')
    with pytest.raises(ValueError):
        decode_ros_image_to_bgr(rgb.tobytes(), 2, 2, 6, '16UC1')


def test_resolve_output_video_path_and_ffmpeg_command(tmp_path: Path) -> None:
    """出力パスの相対解決・拡張子補完と ffmpeg コマンド構築を検証する."""
    resolved = resolve_output_video_path('outputs/sim_clip', base_dir=tmp_path)
    assert resolved == tmp_path / 'outputs' / 'sim_clip.mp4'

    abs_target = tmp_path / 'already.mp4'
    assert resolve_output_video_path(str(abs_target), base_dir=tmp_path) == abs_target

    cmd = build_ffmpeg_command(abs_target, width_px=960, height_px=720, fps=30.0)
    assert cmd[0] == 'ffmpeg'
    assert 'libx264' in cmd
    assert 'yuv420p' in cmd
    assert '+faststart' in cmd
    assert str(abs_target) == cmd[-1]


def test_sim_video_recorder_yaml_matches_gui_default_pose() -> None:
    """設定 YAML が有効であり、デフォルト 30 秒かつ GUI 初期視点と整合することを検証する."""
    pkg_root = Path(__file__).resolve().parent.parent
    yaml_path = pkg_root / 'config' / 'sim_video_recorder.yaml'
    gui_cfg_path = pkg_root / 'config' / 'gz_sim_gui.config'

    with yaml_path.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f)

    params = data['sim_video_recorder']['ros__parameters']
    cam_data = params['camera']
    rec_data = params['recording']

    cam_cfg = OverviewCameraConfig(
        model_name=str(cam_data['model_name']),
        topic=str(cam_data['topic']),
        pose_x_m=float(cam_data['pose_x_m']),
        pose_y_m=float(cam_data['pose_y_m']),
        pose_z_m=float(cam_data['pose_z_m']),
        pose_roll_rad=float(cam_data['pose_roll_rad']),
        pose_pitch_rad=float(cam_data['pose_pitch_rad']),
        pose_yaw_rad=float(cam_data['pose_yaw_rad']),
        width_px=int(cam_data['width_px']),
        height_px=int(cam_data['height_px']),
        fps=float(cam_data['fps']),
        horizontal_fov_rad=float(cam_data['horizontal_fov_rad']),
        near_clip_m=float(cam_data['near_clip_m']),
        far_clip_m=float(cam_data['far_clip_m']),
    )
    validate_camera_config(cam_cfg)

    rec_cfg = RecordingConfig(
        output_path=str(rec_data['output_path']),
        duration_s=float(rec_data['duration_s']),
        trigger_mode=str(rec_data['trigger_mode']),
        duration_mode=str(rec_data['duration_mode']),
        encoder=str(rec_data['encoder']),
        first_frame_timeout_s=float(rec_data['first_frame_timeout_s']),
        trigger_timeout_s=float(rec_data['trigger_timeout_s']),
    )
    validate_recording_config(rec_cfg)
    assert rec_cfg.duration_s == pytest.approx(30.0)

    # gz_sim_gui.config の初期カメラ姿勢と一致していることを確認する
    gui_text = gui_cfg_path.read_text(encoding='utf-8')
    expected_pose = (
        f'<camera_pose>{cam_cfg.pose_x_m:.2f} {cam_cfg.pose_y_m:.2f} '
        f'{cam_cfg.pose_z_m:.2f} {cam_cfg.pose_roll_rad:.1f} '
        f'{cam_cfg.pose_pitch_rad:.3f} {cam_cfg.pose_yaw_rad:.3f}</camera_pose>'
    )
    assert expected_pose in gui_text


def test_video_file_writer_creates_readable_mp4(tmp_path: Path) -> None:
    """動画ライターが OpenCV および利用可能なら ffmpeg で再生可能な MP4 を出力することを検証する."""
    encoders = ['opencv']
    if shutil.which('ffmpeg') is not None:
        encoders.append('ffmpeg')

    for encoder in encoders:
        out_path = tmp_path / f'test_{encoder}.mp4'
        writer = VideoFileWriter(
            output_path=out_path,
            width_px=160,
            height_px=120,
            fps=10.0,
            encoder_mode=encoder,
        )
        for idx in range(5):
            frame = np.full((120, 160, 3), fill_value=idx * 40, dtype=np.uint8)
            writer.write(frame)
        err = writer.close()
        assert err is None
        assert out_path.is_file()
        assert out_path.stat().st_size > 0

        cap = cv2.VideoCapture(str(out_path))
        try:
            assert cap.isOpened() is True
            ok, read_frame = cap.read()
            assert ok is True
            assert read_frame is not None
            assert read_frame.shape == (120, 160, 3)
        finally:
            cap.release()

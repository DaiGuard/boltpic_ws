"""Gazebo 俯瞰カメラ動画録画用の純粋ロジック（SDF 生成・画像デコード・録画制御）."""

from dataclasses import dataclass
import math
from pathlib import Path
from xml.sax.saxutils import escape

import numpy as np


VALID_TRIGGER_MODES: tuple[str, ...] = ('immediate', 'picker_start')
VALID_DURATION_MODES: tuple[str, ...] = ('sim_time', 'wall_time')
VALID_ENCODERS: tuple[str, ...] = ('auto', 'ffmpeg', 'opencv')

_INACTIVE_STATUS_EXACT: frozenset[str] = frozenset({'', 'IDLE', 'STOPPED'})
_INACTIVE_STATUS_PREFIXES: tuple[str, ...] = ('COMPLETED:', 'ERROR:')


@dataclass(frozen=True)
class OverviewCameraConfig:
    """Gazebo ワールドへ配置する俯瞰カメラセンサーの設定."""

    model_name: str = 'sim_overview_camera'
    topic: str = '/sim/overview_camera/image_raw'
    pose_x_m: float = 0.60
    pose_y_m: float = -0.42
    pose_z_m: float = 0.42
    pose_roll_rad: float = 0.0
    pose_pitch_rad: float = 0.426
    pose_yaw_rad: float = 2.453
    width_px: int = 960
    height_px: int = 720
    fps: float = 30.0
    horizontal_fov_rad: float = 1.0472
    near_clip_m: float = 0.05
    far_clip_m: float = 10.0


@dataclass(frozen=True)
class RecordingConfig:
    """動画録画の動作条件と出力先設定."""

    output_path: str = 'outputs/gazebo_bolt_picking_30s.mp4'
    duration_s: float = 30.0
    trigger_mode: str = 'picker_start'
    duration_mode: str = 'sim_time'
    encoder: str = 'auto'
    first_frame_timeout_s: float = 30.0
    trigger_timeout_s: float = 120.0


def validate_camera_config(cfg: OverviewCameraConfig) -> None:
    """俯瞰カメラ設定の妥当性を検証し、不正値なら ValueError を送出する."""
    if not cfg.model_name.strip():
        raise ValueError('camera.model_name は空にできません')
    if not cfg.topic.strip():
        raise ValueError('camera.topic は空にできません')
    if cfg.width_px <= 0 or cfg.height_px <= 0:
        raise ValueError('camera.width_px と camera.height_px は正の整数である必要があります')
    if cfg.fps <= 0.0 or not math.isfinite(cfg.fps):
        raise ValueError('camera.fps は正の有限値である必要があります')
    if not (0.0 < cfg.horizontal_fov_rad < math.pi):
        raise ValueError('camera.horizontal_fov_rad は (0, pi) の範囲である必要があります')
    if cfg.near_clip_m <= 0.0 or cfg.far_clip_m <= cfg.near_clip_m:
        raise ValueError('camera.near_clip_m / far_clip_m の範囲が不正です')


def validate_recording_config(cfg: RecordingConfig) -> None:
    """録画設定の妥当性を検証し、不正値なら ValueError を送出する."""
    if not cfg.output_path.strip():
        raise ValueError('recording.output_path は空にできません')
    if cfg.duration_s <= 0.0 or not math.isfinite(cfg.duration_s):
        raise ValueError('recording.duration_s は正の有限値である必要があります')
    if cfg.trigger_mode not in VALID_TRIGGER_MODES:
        raise ValueError(
            f'recording.trigger_mode は {VALID_TRIGGER_MODES} のいずれかである必要があります: '
            f'{cfg.trigger_mode}'
        )
    if cfg.duration_mode not in VALID_DURATION_MODES:
        raise ValueError(
            f'recording.duration_mode は {VALID_DURATION_MODES} のいずれかである必要があります: '
            f'{cfg.duration_mode}'
        )
    if cfg.encoder not in VALID_ENCODERS:
        raise ValueError(
            f'recording.encoder は {VALID_ENCODERS} のいずれかである必要があります: '
            f'{cfg.encoder}'
        )
    if cfg.first_frame_timeout_s <= 0.0 or not math.isfinite(cfg.first_frame_timeout_s):
        raise ValueError('recording.first_frame_timeout_s は正の有限値である必要があります')
    if cfg.trigger_timeout_s < 0.0 or not math.isfinite(cfg.trigger_timeout_s):
        raise ValueError('recording.trigger_timeout_s は 0 以上の有限値である必要があります')


def generate_overview_camera_sdf(cfg: OverviewCameraConfig) -> str:
    """映像映り込み・物理干渉のない静的俯瞰カメラモデルの SDF XML を生成する."""
    validate_camera_config(cfg)
    model_name = escape(cfg.model_name.strip())
    topic_name = escape(cfg.topic.strip())
    pose_str = (
        f'{cfg.pose_x_m:.6f} {cfg.pose_y_m:.6f} {cfg.pose_z_m:.6f} '
        f'{cfg.pose_roll_rad:.6f} {cfg.pose_pitch_rad:.6f} {cfg.pose_yaw_rad:.6f}'
    )
    return (
        '<?xml version="1.0"?>\n'
        '<sdf version="1.8">\n'
        f'  <model name="{model_name}">\n'
        '    <static>true</static>\n'
        f'    <pose>{pose_str}</pose>\n'
        '    <link name="camera_link">\n'
        '      <sensor name="overview_camera" type="camera">\n'
        '        <always_on>true</always_on>\n'
        f'        <update_rate>{cfg.fps:.6f}</update_rate>\n'
        '        <visualize>false</visualize>\n'
        f'        <topic>{topic_name}</topic>\n'
        '        <camera name="overview_camera">\n'
        f'          <horizontal_fov>{cfg.horizontal_fov_rad:.6f}</horizontal_fov>\n'
        '          <image>\n'
        f'            <width>{cfg.width_px}</width>\n'
        f'            <height>{cfg.height_px}</height>\n'
        '            <format>R8G8B8</format>\n'
        '          </image>\n'
        '          <clip>\n'
        f'            <near>{cfg.near_clip_m:.6f}</near>\n'
        f'            <far>{cfg.far_clip_m:.6f}</far>\n'
        '          </clip>\n'
        '        </camera>\n'
        '      </sensor>\n'
        '    </link>\n'
        '  </model>\n'
        '</sdf>\n'
    )


def should_start_recording_on_status(status_text: str) -> bool:
    """bolt_picker のステータス文字列から録画開始トリガーかを判定する."""
    normalized = status_text.strip().upper()
    if normalized in _INACTIVE_STATUS_EXACT:
        return False
    for prefix in _INACTIVE_STATUS_PREFIXES:
        if normalized.startswith(prefix):
            return False
    return True


def compute_frame_timestamp_s(
    duration_mode: str,
    stamp_sec: int,
    stamp_nanosec: int,
    wall_time_s: float,
) -> float:
    """録画経過時間の計測に使用するフレーム時刻 [s] を算出する."""
    if duration_mode not in VALID_DURATION_MODES:
        raise ValueError(f'未対応の duration_mode です: {duration_mode}')
    if duration_mode == 'wall_time':
        return float(wall_time_s)
    if stamp_sec > 0 or stamp_nanosec > 0:
        return float(stamp_sec) + float(stamp_nanosec) * 1e-9
    return float(wall_time_s)


def is_recording_complete(
    start_time_s: float,
    current_time_s: float,
    duration_s: float,
) -> bool:
    """開始時刻と現在時刻から指定録画時間に到達したかを判定する."""
    if duration_s <= 0.0 or not math.isfinite(duration_s):
        raise ValueError('duration_s は正の有限値である必要があります')
    return (current_time_s - start_time_s) >= duration_s


def decode_ros_image_to_bgr(
    data: bytes | bytearray | memoryview,
    width_px: int,
    height_px: int,
    step: int,
    encoding: str,
) -> np.ndarray:
    """ROS sensor_msgs/Image の生バイト列を OpenCV/ffmpeg 用 BGR 画像配列へ変換する."""
    if width_px <= 0 or height_px <= 0:
        raise ValueError('画像サイズ width_px / height_px は正の整数である必要があります')

    enc = encoding.strip().lower()
    channels_map = {
        'rgb8': 3,
        'bgr8': 3,
        'rgba8': 4,
        'bgra8': 4,
        'mono8': 1,
    }
    if enc not in channels_map:
        raise ValueError(f'未対応の画像エンコーディングです: {encoding}')

    channels = channels_map[enc]
    row_bytes = width_px * channels
    effective_step = step if step > 0 else row_bytes
    if effective_step < row_bytes:
        raise ValueError(
            f'step ({effective_step}) が 1 行あたりの必要バイト数 ({row_bytes}) 未満です'
        )

    required_bytes = effective_step * height_px
    raw = np.frombuffer(data, dtype=np.uint8)
    if raw.size < required_bytes:
        raise ValueError(
            f'画像データ長が不足しています: actual={raw.size}, required={required_bytes}'
        )

    rows = raw[:required_bytes].reshape((height_px, effective_step))
    packed = rows[:, :row_bytes]

    if enc == 'mono8':
        gray = packed.reshape((height_px, width_px))
        return np.ascontiguousarray(np.repeat(gray[:, :, np.newaxis], 3, axis=2))

    img = packed.reshape((height_px, width_px, channels))
    if enc == 'bgr8':
        return np.ascontiguousarray(img)
    if enc == 'rgb8':
        return np.ascontiguousarray(img[:, :, ::-1])
    if enc == 'bgra8':
        return np.ascontiguousarray(img[:, :, :3])
    # rgba8
    return np.ascontiguousarray(img[:, :, 2::-1])


def resolve_output_video_path(raw_path: str, base_dir: Path | None = None) -> Path:
    """出力動画ファイルパスを正規化し、拡張子未指定時は .mp4 を補完する."""
    stripped = raw_path.strip()
    if not stripped:
        raise ValueError('出力動画パスが空です')
    path = Path(stripped).expanduser()
    if not path.is_absolute():
        root = base_dir if base_dir is not None else Path.cwd()
        path = root / path
    if not path.suffix:
        path = path.with_suffix('.mp4')
    return path


def build_ffmpeg_command(
    output_path: Path,
    width_px: int,
    height_px: int,
    fps: float,
    ffmpeg_bin: str = 'ffmpeg',
) -> list[str]:
    """rawvideo (bgr24) 標準入力から H.264 MP4 を生成する ffmpeg コマンドを構築する."""
    if width_px <= 0 or height_px <= 0:
        raise ValueError('width_px / height_px は正の整数である必要があります')
    if fps <= 0.0 or not math.isfinite(fps):
        raise ValueError('fps は正の有限値である必要があります')
    return [
        ffmpeg_bin,
        '-y',
        '-loglevel',
        'error',
        '-f',
        'rawvideo',
        '-pix_fmt',
        'bgr24',
        '-s',
        f'{width_px}x{height_px}',
        '-r',
        f'{fps:.6f}',
        '-i',
        'pipe:0',
        '-vf',
        'pad=ceil(iw/2)*2:ceil(ih/2)*2',
        '-c:v',
        'libx264',
        '-pix_fmt',
        'yuv420p',
        '-movflags',
        '+faststart',
        str(output_path),
    ]

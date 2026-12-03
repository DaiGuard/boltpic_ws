"""Gazebo 俯瞰カメラ動画録画用の純粋ロジック（SDF 生成・画像デコード・録画制御）."""

from dataclasses import dataclass
import math
from pathlib import Path
import shutil
import subprocess
from xml.sax.saxutils import escape

import cv2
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
        '    <pose>0 0 0 0 0 0</pose>\n'
        '    <link name="camera_link">\n'
        f'      <pose>{pose_str}</pose>\n'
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
    """ピッキング制御のステータス文字列から録画開始トリガーかを判定する."""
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


def compute_cfr_frame_repeats(
    elapsed_s: float,
    fps: float,
    written_frames: int,
    max_frames: int,
) -> tuple[int, bool]:
    """定フレームレート動画になるよう (補間フレーム数, 現在フレーム書込要否) を算出する."""
    if fps <= 0.0 or not math.isfinite(fps):
        raise ValueError('fps は正の有限値である必要があります')
    if written_frames < 0 or max_frames <= 0:
        raise ValueError('written_frames >= 0 かつ max_frames > 0 である必要があります')
    if written_frames >= max_frames:
        return (0, False)

    clamped_elapsed_s = max(0.0, elapsed_s)
    target_frames = min(max_frames, int(math.floor(clamped_elapsed_s * fps)) + 1)
    if written_frames == 0:
        return (0, True)
    if target_frames <= written_frames:
        return (0, False)
    gap = target_frames - written_frames
    return (gap - 1, True)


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
    """標準入力の rawvideo (bgr24) から H.264 MP4 を生成する ffmpeg コマンドを構築する."""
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


class VideoFileWriter:
    """動画ファイルを ffmpeg パイプまたは OpenCV VideoWriter で書き出すラッパ."""

    def __init__(
        self,
        output_path: Path,
        width_px: int,
        height_px: int,
        fps: float,
        encoder_mode: str = 'auto',
    ) -> None:
        """出力先ディレクトリを作成し、選択されたエンコーダを初期化する."""
        if encoder_mode not in VALID_ENCODERS:
            raise ValueError(f'未対応の encoder_mode です: {encoder_mode}')
        output_path.parent.mkdir(parents=True, exist_ok=True)
        self._output_path = output_path
        self._width_px = width_px
        self._height_px = height_px
        self._fps = fps
        self._ffmpeg_proc: subprocess.Popen[bytes] | None = None
        self._cv_writer: cv2.VideoWriter | None = None
        self._backend_name = ''
        self._closed = False

        ffmpeg_bin = shutil.which('ffmpeg')
        use_ffmpeg = (
            encoder_mode == 'ffmpeg'
            or (encoder_mode == 'auto' and ffmpeg_bin is not None)
        )
        if use_ffmpeg:
            if ffmpeg_bin is None:
                raise RuntimeError('encoder=ffmpeg が指定されましたが ffmpeg が見つかりません')
            cmd = build_ffmpeg_command(
                output_path=output_path,
                width_px=width_px,
                height_px=height_px,
                fps=fps,
                ffmpeg_bin=ffmpeg_bin,
            )
            self._ffmpeg_proc = subprocess.Popen(
                cmd,
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            self._backend_name = 'ffmpeg(libx264)'
            return

        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        writer = cv2.VideoWriter(str(output_path), fourcc, fps, (width_px, height_px))
        if not writer.isOpened():
            raise RuntimeError(f'OpenCV VideoWriter のオープンに失敗しました: {output_path}')
        self._cv_writer = writer
        self._backend_name = 'opencv(mp4v)'

    @property
    def backend_name(self) -> str:
        """使用中のエンコーダ種別を返す."""
        return self._backend_name

    def write(self, frame_bgr: np.ndarray) -> None:
        """1 フレーム (BGR24) を動画ストリームへ書き込む."""
        if self._closed:
            return
        if frame_bgr.shape[1] != self._width_px or frame_bgr.shape[0] != self._height_px:
            frame_bgr = cv2.resize(frame_bgr, (self._width_px, self._height_px))

        if self._ffmpeg_proc is not None:
            if self._ffmpeg_proc.stdin is None:
                raise RuntimeError('ffmpeg 標準入力パイプが利用できません')
            try:
                self._ffmpeg_proc.stdin.write(frame_bgr.tobytes())
            except BrokenPipeError as exc:
                stderr_text = ''
                if self._ffmpeg_proc.stderr is not None:
                    stderr_text = self._ffmpeg_proc.stderr.read().decode(
                        'utf-8', errors='replace'
                    ).strip()
                raise RuntimeError(f'ffmpeg 書き込みに失敗しました: {stderr_text}') from exc
            return

        if self._cv_writer is not None:
            self._cv_writer.write(frame_bgr)

    def close(self) -> str | None:
        """動画ファイルを安全にクローズし、エラーがあればメッセージを返す."""
        if self._closed:
            return None
        self._closed = True

        if self._ffmpeg_proc is not None:
            proc = self._ffmpeg_proc
            self._ffmpeg_proc = None
            err_msg: str | None = None
            try:
                if proc.stdin is not None and not proc.stdin.closed:
                    proc.stdin.close()
            except OSError as exc:
                err_msg = f'ffmpeg stdin クローズ失敗: {exc}'
            stderr_bytes = b''
            try:
                if proc.stderr is not None:
                    stderr_bytes = proc.stderr.read()
                rc = proc.wait(timeout=15.0)
                if rc != 0:
                    stderr_text = stderr_bytes.decode('utf-8', errors='replace').strip()
                    err_msg = f'ffmpeg 終了コード {rc}: {stderr_text}'
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                err_msg = 'ffmpeg の終了待機がタイムアウトしました'
            finally:
                if proc.stderr is not None and not proc.stderr.closed:
                    proc.stderr.close()
            return err_msg

        if self._cv_writer is not None:
            self._cv_writer.release()
            self._cv_writer = None
        return None

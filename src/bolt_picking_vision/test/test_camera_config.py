"""RealSense D435 設定 YAML およびカメラ起動 Launch の検証テスト."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parent.parent
CONFIG_PATH = PACKAGE_ROOT / 'config' / 'realsense_d435.yaml'
LAUNCH_PATH = PACKAGE_ROOT / 'launch' / 'realsense_camera.launch.py'


def _load_module_from_path(module_name: str, file_path: Path):
    """指定パスの Python ファイルをモジュールとして読み込む."""
    spec = importlib.util.spec_from_file_location(module_name, file_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_realsense_config_matches_official_parameters() -> None:
    """設定 YAML が公式パラメータと互換で、Gazebo 仕様と一致することを検証する."""
    with CONFIG_PATH.open('r', encoding='utf-8') as f:
        config = yaml.safe_load(f)

    assert isinstance(config, dict)
    assert config['enable_color'] is True
    assert config['rgb_camera.color_profile'] == '640x480x30'
    assert config['rgb_camera.color_format'] == 'RGB8'
    assert config['enable_depth'] is False

    # realsense2_camera の rs_launch.py でサポートされるパラメータ名のみを使用していること
    rs_launch_path = (
        Path(get_package_share_directory('realsense2_camera')) / 'launch' / 'rs_launch.py'
    )
    rs_launch_mod = _load_module_from_path('rs_launch', rs_launch_path)
    supported_params = {param['name'] for param in rs_launch_mod.configurable_parameters}

    unsupported_keys = set(config.keys()) - supported_params
    assert not unsupported_keys, f'rs_launch.py 未対応のパラメータが含まれています: {unsupported_keys}'


def test_realsense_launch_defaults_unify_camera_topics() -> None:
    """カメラ起動 Launch が /camera/color/* 相当のデフォルト引数と rs_launch 呼び出しを持つことを検証する."""
    launch_mod = _load_module_from_path('realsense_camera_launch', LAUNCH_PATH)
    ld = launch_mod.generate_launch_description()

    declared_args: dict[str, str] = {}
    include_actions: list[IncludeLaunchDescription] = []
    for entity in ld.entities:
        if isinstance(entity, DeclareLaunchArgument):
            default_val = entity.default_value
            if default_val:
                declared_args[entity.name] = ''.join(
                    sub.text for sub in default_val if hasattr(sub, 'text')
                )
        elif isinstance(entity, IncludeLaunchDescription):
            include_actions.append(entity)

    assert declared_args['camera_namespace'] == '/'
    assert declared_args['camera_name'] == 'camera'
    assert declared_args['config_file'].endswith('config/realsense_d435.yaml')
    assert len(include_actions) == 1

    # 宣言した全 Launch 引数が rs_launch.py のサポート対象に含まれ、警告が出ないこと
    rs_launch_path = (
        Path(get_package_share_directory('realsense2_camera')) / 'launch' / 'rs_launch.py'
    )
    rs_launch_mod = _load_module_from_path('rs_launch_for_args', rs_launch_path)
    supported_params = {param['name'] for param in rs_launch_mod.configurable_parameters}
    unsupported_args = set(declared_args.keys()) - supported_params
    assert not unsupported_args, f'rs_launch.py 未対応の Launch 引数: {unsupported_args}'

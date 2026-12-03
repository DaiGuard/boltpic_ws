"""RViz2 設定ファイルと Sim 真値マーカ生成ロジックの単体テスト."""

import math
from pathlib import Path

from bolt_picking_sim.bolt_spawner_utils import (
    ArucoMarkerSpec,
    BoltCaseConfig,
    SpawnedBolt,
)
from bolt_picking_sim.sim_rviz_marker_utils import (
    build_sim_scene_marker_array,
    horizontal_cylinder_quaternion_xyzw,
    NS_SIM_ARUCO_MARKERS,
    NS_SIM_BOLT_CASE,
    NS_SIM_BOLTS,
    yaw_to_quaternion_xyzw,
)
from builtin_interfaces.msg import Time as TimeMsg
from visualization_msgs.msg import Marker
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parent.parent
RVIZ_CONFIG_PATH = PACKAGE_ROOT / 'rviz' / 'bolt_picking.rviz'


def _rotate_z_axis_by_quat(
    quat_xyzw: tuple[float, float, float, float],
) -> tuple[float, float, float]:
    """クォータニオン (x, y, z, w) で単位 Z ベクトル (0, 0, 1) を回転した結果を返す."""
    qx, qy, qz, qw = quat_xyzw
    vx = 2.0 * (qx * qz + qw * qy)
    vy = 2.0 * (qy * qz - qw * qx)
    vz = 1.0 - 2.0 * (qx * qx + qy * qy)
    return (vx, vy, vz)


def test_rviz_config_contains_required_displays() -> None:
    """bolt_picking.rviz が必須 Display・Fixed Frame・QoS 設定を含むことを検証する."""
    assert RVIZ_CONFIG_PATH.is_file()
    data = yaml.safe_load(RVIZ_CONFIG_PATH.read_text(encoding='utf-8'))
    vis_mgr = data['Visualization Manager']
    assert vis_mgr['Global Options']['Fixed Frame'] == 'magician_root_link'

    displays = vis_mgr['Displays']
    displays_by_name = {d['Name']: d for d in displays}

    # RobotModel: 後起動でもロボットが表示されるよう Transient Local を指定
    robot_model = displays_by_name['RobotModel']
    assert robot_model['Class'] == 'rviz_default_plugins/RobotModel'
    assert robot_model['Description Topic']['Value'] == '/robot_description'
    assert robot_model['Description Topic']['Durability Policy'] == 'Transient Local'

    # TF・TCP・推定 PoseArray
    assert displays_by_name['TF']['Class'] == 'rviz_default_plugins/TF'
    assert displays_by_name['Dobot TCP']['Topic']['Value'] == '/dobot_TCP'
    assert (
        displays_by_name['Estimated Bolt Poses']['Topic']['Value']
        == '/bolt_pose_estimator/bolt_poses'
    )

    # 3D 可視化 MarkerArray（推定結果 & Sim 真値）
    est_markers = displays_by_name['Pose Estimation Markers']
    assert est_markers['Class'] == 'rviz_default_plugins/MarkerArray'
    assert est_markers['Topic']['Value'] == '/bolt_pose_estimator/markers'

    sim_markers = displays_by_name['Sim Ground Truth Markers']
    assert sim_markers['Class'] == 'rviz_default_plugins/MarkerArray'
    assert sim_markers['Topic']['Value'] == '/bolt_spawner/markers'
    assert sim_markers['Topic']['Durability Policy'] == 'Transient Local'

    # デバッグ画像・カメラ画像
    assert (
        displays_by_name['Pose Estimator Debug']['Topic']['Value']
        == '/bolt_pose_estimator/debug_image'
    )
    assert (
        displays_by_name['YOLO Detector Debug']['Topic']['Value']
        == '/bolt_detector/debug_image'
    )
    raw_cam = displays_by_name['Raw Camera Image']
    assert raw_cam['Topic']['Value'] == '/camera/color/image_raw'
    assert raw_cam['Topic']['Reliability Policy'] == 'Best Effort'


def test_horizontal_cylinder_quaternion_aligns_with_yaw() -> None:
    """水平円柱クォータニオンが yaw_rad に応じて XY 平面の正しい方向を向くことを検証する."""
    for yaw_deg in (0.0, 45.0, 90.0, 180.0, -60.0):
        yaw_rad = math.radians(yaw_deg)
        quat = horizontal_cylinder_quaternion_xyzw(yaw_rad)
        norm = math.sqrt(sum(c * c for c in quat))
        assert abs(norm - 1.0) < 1e-9

        vx, vy, vz = _rotate_z_axis_by_quat(quat)
        assert abs(vx - math.cos(yaw_rad)) < 1e-6
        assert abs(vy - math.sin(yaw_rad)) < 1e-6
        assert abs(vz) < 1e-6

    yaw_q = yaw_to_quaternion_xyzw(math.pi / 2.0)
    assert abs(yaw_q[2] - math.sin(math.pi / 4.0)) < 1e-9
    assert abs(yaw_q[3] - math.cos(math.pi / 4.0)) < 1e-9


def test_build_sim_scene_marker_array_structure() -> None:
    """Sim 真値 MarkerArray がケース・ArUco・ボルトと DELETEALL を正しく構成することを検証する."""
    case_cfg = BoltCaseConfig()
    arucos = [
        ArucoMarkerSpec(model_name='aruco_marker_0', marker_id=0, x_m=0.195, y_m=0.135),
        ArucoMarkerSpec(model_name='aruco_marker_1', marker_id=1, x_m=0.185, y_m=-0.072),
        ArucoMarkerSpec(model_name='aruco_marker_2', marker_id=2, x_m=0.100, y_m=0.135),
    ]
    bolts = [
        SpawnedBolt(
            name='bolt_0',
            size_name='M8',
            shaft_diameter_mm=8.0,
            length_mm=20.0,
            head_width_across_flats_mm=13.0,
            head_height_mm=5.3,
            x_m=0.17,
            y_m=0.03,
            z_m=0.008,
            yaw_rad=0.4,
            material_name='stainless',
        ),
        SpawnedBolt(
            name='bolt_1',
            size_name='M6',
            shaft_diameter_mm=6.0,
            length_mm=15.0,
            head_width_across_flats_mm=10.0,
            head_height_mm=4.0,
            x_m=0.19,
            y_m=0.01,
            z_m=0.007,
            yaw_rad=-0.8,
            material_name='cast_iron',
        ),
    ]

    marker_array = build_sim_scene_marker_array(
        stamp_msg=TimeMsg(),
        frame_id='magician_root_link',
        case_cfg=case_cfg,
        aruco_markers=arucos,
        bolts=bolts,
    )

    assert marker_array.markers[0].action == Marker.DELETEALL
    case_markers = [m for m in marker_array.markers if m.ns == NS_SIM_BOLT_CASE]
    aruco_markers = [m for m in marker_array.markers if m.ns == NS_SIM_ARUCO_MARKERS]
    bolt_markers = [m for m in marker_array.markers if m.ns == NS_SIM_BOLTS]

    # 底板 + 4 面壁 = 5
    assert len(case_markers) == 5
    # 3 マーカ x (プレート + ラベル) = 6
    assert len(aruco_markers) == 6
    # 2 ボルト x (円柱 + ラベル) = 4
    assert len(bolt_markers) == 4
    assert all(m.header.frame_id == 'magician_root_link' for m in marker_array.markers)

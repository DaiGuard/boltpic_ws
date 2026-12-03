"""RViz2 マーカ生成ロジック（bolt_picking_vision）の単体テスト."""

import math
from pathlib import Path

from bolt_picking_vision.aruco_plane_utils import (
    ArucoMarkerPoseCam,
    BoltPose3D,
    Plane3DCam,
)
from bolt_picking_vision.rviz_marker_utils import (
    build_pose_estimator_marker_array,
    compute_workspace_boundary_points_m,
    NS_ARUCO_MARKERS,
    NS_BOLT_POSES,
    NS_WORK_PLANE,
    NS_WORKSPACE_BOUNDARY,
    rotation_matrix_to_quaternion_xyzw,
)
from builtin_interfaces.msg import Time as TimeMsg
import numpy as np
from visualization_msgs.msg import Marker
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parent.parent
ARUCO_PARAMS_PATH = PACKAGE_ROOT / 'config' / 'aruco_plane_params.yaml'


def _quat_to_rotation_matrix(
    quat_xyzw: tuple[float, float, float, float],
) -> np.ndarray:
    """クォータニオン (x, y, z, w) を 3x3 回転行列へ逆変換する."""
    qx, qy, qz, qw = quat_xyzw
    return np.array(
        [
            [
                1.0 - 2.0 * (qy * qy + qz * qz),
                2.0 * (qx * qy - qz * qw),
                2.0 * (qx * qz + qy * qw),
            ],
            [
                2.0 * (qx * qy + qz * qw),
                1.0 - 2.0 * (qx * qx + qz * qz),
                2.0 * (qy * qz - qx * qw),
            ],
            [
                2.0 * (qx * qz - qy * qw),
                2.0 * (qy * qz + qx * qw),
                1.0 - 2.0 * (qx * qx + qy * qy),
            ],
        ],
        dtype=np.float64,
    )


def test_rotation_matrix_to_quaternion_roundtrip() -> None:
    """各軸回転（180 度含む）で回転行列 → クォータニオン変換が正確であることを検証する."""
    angles = (0.0, math.pi / 4.0, math.pi / 2.0, math.pi)
    for angle in angles:
        c, s = math.cos(angle), math.sin(angle)
        mats = [
            np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64),
            np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64),
            np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64),
        ]
        for rot in mats:
            quat = rotation_matrix_to_quaternion_xyzw(rot)
            assert abs(math.sqrt(sum(v * v for v in quat)) - 1.0) < 1e-9
            reconstructed = _quat_to_rotation_matrix(quat)
            assert np.allclose(reconstructed, rot, atol=1e-6)


def test_compute_workspace_boundary_points() -> None:
    """Dobot 可動範囲の扇形点列が閉ループかつ指定半径・角度内に収まることを検証する."""
    pts = compute_workspace_boundary_points_m(
        min_radius_m=0.08,
        max_radius_m=0.32,
        min_yaw_deg=-125.0,
        max_yaw_deg=125.0,
        z_m=0.006,
        num_arc_segments=16,
    )
    # 外弧 17 点 + 内弧 17 点 + 閉ループ 1 点 = 35 点
    assert len(pts) == 35
    assert pts[0] == pts[-1]
    for px, py, pz in pts:
        radius = math.hypot(px, py)
        assert 0.08 - 1e-9 <= radius <= 0.32 + 1e-9
        assert abs(pz - 0.006) < 1e-9

    assert compute_workspace_boundary_points_m(0.32, 0.08, -90.0, 90.0) == []


def test_build_pose_estimator_marker_array_full_and_empty() -> None:
    """通常検出時と未検出時の MarkerArray 構成（namespace・件数・DELETEALL）を検証する."""
    eye = np.eye(3, dtype=np.float64)
    normal = np.array([0.0, 0.0, -1.0], dtype=np.float64)
    rvec = np.zeros(3, dtype=np.float64)
    corners = np.zeros((4, 2), dtype=np.float64)

    marker_poses = [
        ArucoMarkerPoseCam(
            marker_id=0,
            corners_px=corners,
            position_cam_m=np.array([0.0, 0.0, 0.3], dtype=np.float64),
            rotation_cam_from_marker=eye,
            rvec_cam=rvec,
            normal_cam=normal,
            reprojection_error_px=0.5,
        ),
        ArucoMarkerPoseCam(
            marker_id=1,
            corners_px=corners,
            position_cam_m=np.array([0.1, 0.0, 0.3], dtype=np.float64),
            rotation_cam_from_marker=eye,
            rvec_cam=rvec,
            normal_cam=normal,
            reprojection_error_px=0.5,
        ),
        ArucoMarkerPoseCam(
            marker_id=2,
            corners_px=corners,
            position_cam_m=np.array([0.0, 0.1, 0.3], dtype=np.float64),
            rotation_cam_from_marker=eye,
            rvec_cam=rvec,
            normal_cam=normal,
            reprojection_error_px=0.5,
        ),
    ]
    plane_cam = Plane3DCam(
        normal_cam=normal,
        d_m=0.3,
        marker_ids=(0, 1, 2),
        triangle_area_m2=0.005,
        max_normal_angle_deg=1.0,
    )
    bolt_poses = [
        BoltPose3D(
            class_name='bolt',
            confidence=0.88,
            center_x_px=320.0,
            center_y_px=240.0,
            position_cam_m=(0.02, 0.02, 0.3),
            position_base_m=(0.175, 0.032, 0.006),
        ),
    ]

    full_array = build_pose_estimator_marker_array(
        stamp_msg=TimeMsg(),
        target_frame_id='magician_root_link',
        camera_frame_id='camera_optical_frame',
        marker_poses=marker_poses,
        plane_cam=plane_cam,
        bolt_poses=bolt_poses,
        marker_size_m=0.025,
        workspace_enabled=True,
        workspace_min_radius_m=0.08,
        workspace_max_radius_m=0.32,
        workspace_min_yaw_deg=-125.0,
        workspace_max_yaw_deg=125.0,
        workspace_z_m=0.006,
    )

    assert full_array.markers[0].action == Marker.DELETEALL
    aruco_ms = [m for m in full_array.markers if m.ns == NS_ARUCO_MARKERS]
    plane_ms = [m for m in full_array.markers if m.ns == NS_WORK_PLANE]
    bolt_ms = [m for m in full_array.markers if m.ns == NS_BOLT_POSES]
    ws_ms = [m for m in full_array.markers if m.ns == NS_WORKSPACE_BOUNDARY]

    assert len(aruco_ms) == 6
    assert all(m.header.frame_id == 'camera_optical_frame' for m in aruco_ms)
    assert len(plane_ms) == 2
    assert len(plane_ms[0].points) == 6
    assert len(plane_ms[1].points) == 2
    assert len(bolt_ms) == 2
    assert all(m.header.frame_id == 'magician_root_link' for m in bolt_ms)
    assert len(ws_ms) == 1

    # 未検出・平面なし時は DELETEALL と可動範囲のみ残ること
    empty_array = build_pose_estimator_marker_array(
        stamp_msg=TimeMsg(),
        target_frame_id='magician_root_link',
        camera_frame_id='camera_optical_frame',
        marker_poses=[],
        plane_cam=None,
        bolt_poses=[],
        marker_size_m=0.025,
        workspace_enabled=True,
        workspace_min_radius_m=0.08,
        workspace_max_radius_m=0.32,
        workspace_min_yaw_deg=-125.0,
        workspace_max_yaw_deg=125.0,
        workspace_z_m=0.006,
    )
    assert empty_array.markers[0].action == Marker.DELETEALL
    assert not any(m.ns == NS_ARUCO_MARKERS for m in empty_array.markers)
    assert not any(m.ns == NS_WORK_PLANE for m in empty_array.markers)
    assert not any(m.ns == NS_BOLT_POSES for m in empty_array.markers)
    assert len([m for m in empty_array.markers if m.ns == NS_WORKSPACE_BOUNDARY]) == 1


def test_aruco_plane_params_includes_marker_settings() -> None:
    """設定ファイル aruco_plane_params.yaml に RViz2 マーカ設定が含まれることを検証する."""
    data = yaml.safe_load(ARUCO_PARAMS_PATH.read_text(encoding='utf-8'))
    params = data['bolt_pose_estimator']['ros__parameters']
    assert params['markers_topic'] == '/bolt_pose_estimator/markers'
    assert params['publish_markers'] is True

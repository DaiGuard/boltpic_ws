"""ボルト 3D 位置推定結果を RViz2 で可視化するための MarkerArray 生成ユーティリティ."""

from collections.abc import Sequence
import math

from bolt_picking_vision.aruco_plane_utils import (
    ArucoMarkerPoseCam,
    BoltPose3D,
    Plane3DCam,
)
from geometry_msgs.msg import Point
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray


NS_ARUCO_MARKERS = 'aruco_markers'
NS_WORK_PLANE = 'work_plane'
NS_BOLT_POSES = 'bolt_poses'
NS_WORKSPACE_BOUNDARY = 'workspace_boundary'


def rotation_matrix_to_quaternion_xyzw(
    rot_mat: np.ndarray,
) -> tuple[float, float, float, float]:
    """3x3 回転行列を正規化済みクォータニオン (x, y, z, w) へ変換する."""
    r = np.asarray(rot_mat, dtype=np.float64).reshape(3, 3)
    trace = float(r[0, 0] + r[1, 1] + r[2, 2])
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        qw = 0.25 * s
        qx = (r[2, 1] - r[1, 2]) / s
        qy = (r[0, 2] - r[2, 0]) / s
        qz = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        qw = (r[2, 1] - r[1, 2]) / s
        qx = 0.25 * s
        qy = (r[0, 1] + r[1, 0]) / s
        qz = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        qw = (r[0, 2] - r[2, 0]) / s
        qx = (r[0, 1] + r[1, 0]) / s
        qy = 0.25 * s
        qz = (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        qw = (r[1, 0] - r[0, 1]) / s
        qx = (r[0, 2] + r[2, 0]) / s
        qy = (r[1, 2] + r[2, 1]) / s
        qz = 0.25 * s

    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (float(qx / norm), float(qy / norm), float(qz / norm), float(qw / norm))


def compute_workspace_boundary_points_m(
    min_radius_m: float,
    max_radius_m: float,
    min_yaw_deg: float,
    max_yaw_deg: float,
    z_m: float = 0.0,
    num_arc_segments: int = 48,
) -> list[tuple[float, float, float]]:
    """Dobot 可動範囲（XY 扇形）の閉じた輪郭点列 [m] を生成する."""
    if max_radius_m <= 0.0 or max_radius_m <= min_radius_m:
        return []
    segments = max(4, int(num_arc_segments))
    min_yaw_rad = math.radians(min_yaw_deg)
    max_yaw_rad = math.radians(max_yaw_deg)
    if max_yaw_rad <= min_yaw_rad:
        return []

    points: list[tuple[float, float, float]] = []
    # 外弧（min_yaw -> max_yaw）
    for i in range(segments + 1):
        ratio = i / segments
        angle_rad = min_yaw_rad + (max_yaw_rad - min_yaw_rad) * ratio
        points.append((
            max_radius_m * math.cos(angle_rad),
            max_radius_m * math.sin(angle_rad),
            z_m,
        ))
    # 内弧（max_yaw -> min_yaw）
    inner_r_m = max(0.0, min_radius_m)
    for i in range(segments, -1, -1):
        ratio = i / segments
        angle_rad = min_yaw_rad + (max_yaw_rad - min_yaw_rad) * ratio
        points.append((
            inner_r_m * math.cos(angle_rad),
            inner_r_m * math.sin(angle_rad),
            z_m,
        ))
    # 始点に戻して輪郭を閉じる
    points.append(points[0])
    return points


def _make_point(x_m: float, y_m: float, z_m: float) -> Point:
    """座標タプルから geometry_msgs/Point を生成する."""
    pt = Point()
    pt.x = float(x_m)
    pt.y = float(y_m)
    pt.z = float(z_m)
    return pt


def _make_delete_all_marker(frame_id: str, stamp_msg) -> Marker:
    """古い可視化マーカを一括消去する DELETEALL マーカを生成する."""
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp_msg
    marker.action = Marker.DELETEALL
    return marker


def build_pose_estimator_marker_array(
    *,
    stamp_msg,
    target_frame_id: str,
    camera_frame_id: str,
    marker_poses: Sequence[ArucoMarkerPoseCam],
    plane_cam: Plane3DCam | None,
    bolt_poses: Sequence[BoltPose3D],
    marker_size_m: float,
    workspace_enabled: bool,
    workspace_min_radius_m: float,
    workspace_max_radius_m: float,
    workspace_min_yaw_deg: float,
    workspace_max_yaw_deg: float,
    workspace_z_m: float,
    normal_arrow_length_m: float = 0.05,
    bolt_sphere_diameter_m: float = 0.012,
) -> MarkerArray:
    """推定した ArUco マーカ・3 点作業平面・ボルト 3D 位置・可動範囲の MarkerArray を組み立てる."""
    marker_array = MarkerArray()
    # RViz2 の DELETEALL は同一ディスプレイ内の全 namespace を消去するため、
    # 先頭で一括クリアしてから全カテゴリの最新マーカを再構築する。
    marker_array.markers.append(_make_delete_all_marker(target_frame_id, stamp_msg))

    # 1. ArUco マーカ（カメラ光学フレーム基準）
    if camera_frame_id and marker_poses:
        for idx, aruco in enumerate(marker_poses):
            pos = np.asarray(aruco.position_cam_m, dtype=np.float64).reshape(3)
            qx, qy, qz, qw = rotation_matrix_to_quaternion_xyzw(
                aruco.rotation_cam_from_marker
            )

            plate = Marker()
            plate.header.frame_id = camera_frame_id
            plate.header.stamp = stamp_msg
            plate.ns = NS_ARUCO_MARKERS
            plate.id = idx * 2
            plate.type = Marker.CUBE
            plate.action = Marker.ADD
            plate.pose.position.x = float(pos[0])
            plate.pose.position.y = float(pos[1])
            plate.pose.position.z = float(pos[2])
            plate.pose.orientation.x = qx
            plate.pose.orientation.y = qy
            plate.pose.orientation.z = qz
            plate.pose.orientation.w = qw
            plate.scale.x = float(marker_size_m)
            plate.scale.y = float(marker_size_m)
            plate.scale.z = 0.002
            plate.color.r = 0.15
            plate.color.g = 0.85
            plate.color.b = 0.25
            plate.color.a = 0.85
            marker_array.markers.append(plate)

            normal = np.asarray(aruco.normal_cam, dtype=np.float64).reshape(3)
            label_pos = pos + normal * 0.018
            label = Marker()
            label.header.frame_id = camera_frame_id
            label.header.stamp = stamp_msg
            label.ns = NS_ARUCO_MARKERS
            label.id = idx * 2 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(label_pos[0])
            label.pose.position.y = float(label_pos[1])
            label.pose.position.z = float(label_pos[2])
            label.pose.orientation.w = 1.0
            label.scale.z = 0.012
            label.color.r = 0.85
            label.color.g = 1.0
            label.color.b = 0.85
            label.color.a = 1.0
            label.text = f'ArUco ID:{aruco.marker_id}'
            marker_array.markers.append(label)

    # 2. 推定 3 点作業平面・法線ベクトル（カメラ光学フレーム基準）
    if camera_frame_id and plane_cam is not None:
        poses_by_id = {m.marker_id: m for m in marker_poses}
        if all(mid in poses_by_id for mid in plane_cam.marker_ids):
            tri_pts = [
                np.asarray(poses_by_id[mid].position_cam_m, dtype=np.float64).reshape(3)
                for mid in plane_cam.marker_ids
            ]
            plane_tri = Marker()
            plane_tri.header.frame_id = camera_frame_id
            plane_tri.header.stamp = stamp_msg
            plane_tri.ns = NS_WORK_PLANE
            plane_tri.id = 0
            plane_tri.type = Marker.TRIANGLE_LIST
            plane_tri.action = Marker.ADD
            plane_tri.pose.orientation.w = 1.0
            plane_tri.scale.x = 1.0
            plane_tri.scale.y = 1.0
            plane_tri.scale.z = 1.0
            plane_tri.color.r = 0.1
            plane_tri.color.g = 0.75
            plane_tri.color.b = 0.95
            plane_tri.color.a = 0.30
            # 裏面カリング対策として表裏の両面を登録する
            p0, p1, p2 = tri_pts
            for pt in (p0, p1, p2, p0, p2, p1):
                plane_tri.points.append(_make_point(pt[0], pt[1], pt[2]))
            marker_array.markers.append(plane_tri)

            centroid = (p0 + p1 + p2) / 3.0
            normal_vec = np.asarray(plane_cam.normal_cam, dtype=np.float64).reshape(3)
            tip = centroid + normal_vec * float(normal_arrow_length_m)
            normal_arrow = Marker()
            normal_arrow.header.frame_id = camera_frame_id
            normal_arrow.header.stamp = stamp_msg
            normal_arrow.ns = NS_WORK_PLANE
            normal_arrow.id = 1
            normal_arrow.type = Marker.ARROW
            normal_arrow.action = Marker.ADD
            normal_arrow.pose.orientation.w = 1.0
            normal_arrow.scale.x = 0.004
            normal_arrow.scale.y = 0.009
            normal_arrow.scale.z = 0.012
            normal_arrow.color.r = 1.0
            normal_arrow.color.g = 0.85
            normal_arrow.color.b = 0.1
            normal_arrow.color.a = 0.95
            normal_arrow.points.append(_make_point(centroid[0], centroid[1], centroid[2]))
            normal_arrow.points.append(_make_point(tip[0], tip[1], tip[2]))
            marker_array.markers.append(normal_arrow)

    # 3. 推定ボルト 3D 位置（ロボットベース座標系基準）
    for idx, bolt in enumerate(bolt_poses):
        if bolt.position_base_m is None:
            continue
        bx_m, by_m, bz_m = bolt.position_base_m

        sphere = Marker()
        sphere.header.frame_id = target_frame_id
        sphere.header.stamp = stamp_msg
        sphere.ns = NS_BOLT_POSES
        sphere.id = idx * 2
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = float(bx_m)
        sphere.pose.position.y = float(by_m)
        sphere.pose.position.z = float(bz_m)
        sphere.pose.orientation.w = 1.0
        sphere.scale.x = float(bolt_sphere_diameter_m)
        sphere.scale.y = float(bolt_sphere_diameter_m)
        sphere.scale.z = float(bolt_sphere_diameter_m)
        sphere.color.r = 1.0
        sphere.color.g = 0.25
        sphere.color.b = 0.15
        sphere.color.a = 0.95
        marker_array.markers.append(sphere)

        label = Marker()
        label.header.frame_id = target_frame_id
        label.header.stamp = stamp_msg
        label.ns = NS_BOLT_POSES
        label.id = idx * 2 + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = float(bx_m)
        label.pose.position.y = float(by_m)
        label.pose.position.z = float(bz_m) + 0.020
        label.pose.orientation.w = 1.0
        label.scale.z = 0.011
        label.color.r = 1.0
        label.color.g = 0.95
        label.color.b = 0.4
        label.color.a = 1.0
        label.text = (
            f'#{idx} ({bx_m * 1000.0:.0f}, {by_m * 1000.0:.0f}, '
            f'{bz_m * 1000.0:.0f})mm {bolt.confidence:.2f}'
        )
        marker_array.markers.append(label)

    # 4. Dobot 可動範囲の XY ワークスペース境界（ロボットベース座標系基準）
    if workspace_enabled:
        boundary_pts = compute_workspace_boundary_points_m(
            min_radius_m=workspace_min_radius_m,
            max_radius_m=workspace_max_radius_m,
            min_yaw_deg=workspace_min_yaw_deg,
            max_yaw_deg=workspace_max_yaw_deg,
            z_m=workspace_z_m,
        )
        if boundary_pts:
            ws_line = Marker()
            ws_line.header.frame_id = target_frame_id
            ws_line.header.stamp = stamp_msg
            ws_line.ns = NS_WORKSPACE_BOUNDARY
            ws_line.id = 0
            ws_line.type = Marker.LINE_STRIP
            ws_line.action = Marker.ADD
            ws_line.pose.orientation.w = 1.0
            ws_line.scale.x = 0.0025
            ws_line.color.r = 0.75
            ws_line.color.g = 0.85
            ws_line.color.b = 1.0
            ws_line.color.a = 0.55
            for px_m, py_m, pz_m in boundary_pts:
                ws_line.points.append(_make_point(px_m, py_m, pz_m))
            marker_array.markers.append(ws_line)

    return marker_array

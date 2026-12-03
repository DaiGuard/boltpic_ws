"""Gazebo スポーン初期配置（ケース・ArUco・ボルト）の RViz2 MarkerArray 生成ユーティリティ."""

from collections.abc import Sequence
import math

from bolt_picking_sim.bolt_spawner_utils import (
    ArucoMarkerSpec,
    BoltCaseConfig,
    SpawnedBolt,
)
from visualization_msgs.msg import Marker, MarkerArray


NS_SIM_BOLT_CASE = 'sim_bolt_case'
NS_SIM_ARUCO_MARKERS = 'sim_aruco_markers'
NS_SIM_BOLTS = 'sim_bolts'


def yaw_to_quaternion_xyzw(yaw_rad: float) -> tuple[float, float, float, float]:
    """Z 軸まわりの Yaw 角 [rad] をクォータニオン (x, y, z, w) へ変換する."""
    half_rad = yaw_rad / 2.0
    return (0.0, 0.0, math.sin(half_rad), math.cos(half_rad))


def horizontal_cylinder_quaternion_xyzw(
    yaw_rad: float,
) -> tuple[float, float, float, float]:
    """Z 軸円柱を水平 (+X 向き) に倒して Z 軸まわりに yaw_rad 回転するクォータニオンを返す."""
    sy = math.sin(math.pi / 4.0)
    cy = math.cos(math.pi / 4.0)
    sz = math.sin(yaw_rad / 2.0)
    cz = math.cos(yaw_rad / 2.0)
    return (-sz * sy, cz * sy, sz * cy, cz * cy)


def _make_delete_all_marker(frame_id: str, stamp_msg) -> Marker:
    """同一 MarkerArray ディスプレイ内の古いマーカを一括消去するマーカを生成する."""
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp_msg
    marker.action = Marker.DELETEALL
    return marker


def _make_box_marker(
    *,
    frame_id: str,
    stamp_msg,
    ns: str,
    marker_id: int,
    pos_xyz_m: tuple[float, float, float],
    size_xyz_m: tuple[float, float, float],
    rgba: tuple[float, float, float, float],
    quat_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0),
) -> Marker:
    """直方体（CUBE）マーカを生成する."""
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = stamp_msg
    marker.ns = ns
    marker.id = marker_id
    marker.type = Marker.CUBE
    marker.action = Marker.ADD
    marker.pose.position.x = float(pos_xyz_m[0])
    marker.pose.position.y = float(pos_xyz_m[1])
    marker.pose.position.z = float(pos_xyz_m[2])
    marker.pose.orientation.x = float(quat_xyzw[0])
    marker.pose.orientation.y = float(quat_xyzw[1])
    marker.pose.orientation.z = float(quat_xyzw[2])
    marker.pose.orientation.w = float(quat_xyzw[3])
    marker.scale.x = float(size_xyz_m[0])
    marker.scale.y = float(size_xyz_m[1])
    marker.scale.z = float(size_xyz_m[2])
    marker.color.r = float(rgba[0])
    marker.color.g = float(rgba[1])
    marker.color.b = float(rgba[2])
    marker.color.a = float(rgba[3])
    return marker


def build_sim_scene_marker_array(
    *,
    stamp_msg,
    frame_id: str,
    case_cfg: BoltCaseConfig,
    aruco_markers: Sequence[ArucoMarkerSpec],
    bolts: Sequence[SpawnedBolt],
    include_case: bool = True,
    include_aruco_markers: bool = True,
) -> MarkerArray:
    """スポーン初期配置（ボルトケース・ArUco・ボルト真値）の MarkerArray を組み立てる."""
    marker_array = MarkerArray()
    marker_array.markers.append(_make_delete_all_marker(frame_id, stamp_msg))

    # 1. ボルトケース（底板 + 4 面壁）
    if include_case:
        cx = case_cfg.center_x_m
        cy = case_cfg.center_y_m
        bz = case_cfg.base_z_m
        bt = max(0.001, case_cfg.bottom_thickness_m)
        wt = case_cfg.wall_thickness_m
        wh = case_cfg.wall_height_m
        ox = case_cfg.outer_length_x_m
        oy = case_cfg.outer_width_y_m
        ix = case_cfg.inner_length_x_m
        iy = case_cfg.inner_width_y_m
        wall_z = bz + bt + wh / 2.0
        case_rgba = (0.45, 0.48, 0.54, 0.55)

        case_parts = [
            # 底板
            ((cx, cy, bz + bt / 2.0), (ox, oy, bt)),
            # +X 側壁 / -X 側壁
            ((cx + (ix + wt) / 2.0, cy, wall_z), (wt, oy, wh)),
            ((cx - (ix + wt) / 2.0, cy, wall_z), (wt, oy, wh)),
            # +Y 側壁 / -Y 側壁
            ((cx, cy + (iy + wt) / 2.0, wall_z), (ix, wt, wh)),
            ((cx, cy - (iy + wt) / 2.0, wall_z), (ix, wt, wh)),
        ]
        for idx, (pos_xyz, size_xyz) in enumerate(case_parts):
            marker_array.markers.append(
                _make_box_marker(
                    frame_id=frame_id,
                    stamp_msg=stamp_msg,
                    ns=NS_SIM_BOLT_CASE,
                    marker_id=idx,
                    pos_xyz_m=pos_xyz,
                    size_xyz_m=size_xyz,
                    rgba=case_rgba,
                )
            )

    # 2. ArUco マーカ真値プレート
    if include_aruco_markers:
        for idx, aruco in enumerate(aruco_markers):
            thickness_m = max(0.001, aruco.plate_thickness_m)
            plate_size_m = aruco.plate_size_m
            quat = yaw_to_quaternion_xyzw(aruco.yaw_rad)
            marker_array.markers.append(
                _make_box_marker(
                    frame_id=frame_id,
                    stamp_msg=stamp_msg,
                    ns=NS_SIM_ARUCO_MARKERS,
                    marker_id=idx * 2,
                    pos_xyz_m=(aruco.x_m, aruco.y_m, aruco.z_m + thickness_m / 2.0),
                    size_xyz_m=(plate_size_m, plate_size_m, thickness_m),
                    rgba=(0.92, 0.92, 0.92, 0.65),
                    quat_xyzw=quat,
                )
            )

            label = Marker()
            label.header.frame_id = frame_id
            label.header.stamp = stamp_msg
            label.ns = NS_SIM_ARUCO_MARKERS
            label.id = idx * 2 + 1
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(aruco.x_m)
            label.pose.position.y = float(aruco.y_m)
            label.pose.position.z = float(aruco.surface_z_m + 0.010)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.009
            label.color.r = 0.90
            label.color.g = 0.90
            label.color.b = 0.95
            label.color.a = 0.85
            label.text = f'GT ArUco:{aruco.marker_id}'
            marker_array.markers.append(label)

    # 3. スポーン済みボルト初期真値（円柱近似 + ラベル）
    for idx, bolt in enumerate(bolts):
        qx, qy, qz, qw = horizontal_cylinder_quaternion_xyzw(bolt.yaw_rad)
        cyl = Marker()
        cyl.header.frame_id = frame_id
        cyl.header.stamp = stamp_msg
        cyl.ns = NS_SIM_BOLTS
        cyl.id = idx * 2
        cyl.type = Marker.CYLINDER
        cyl.action = Marker.ADD
        cyl.pose.position.x = float(bolt.x_m)
        cyl.pose.position.y = float(bolt.y_m)
        cyl.pose.position.z = float(bolt.z_m)
        cyl.pose.orientation.x = qx
        cyl.pose.orientation.y = qy
        cyl.pose.orientation.z = qz
        cyl.pose.orientation.w = qw
        diameter_m = bolt.head_width_across_flats_m
        cyl.scale.x = float(diameter_m)
        cyl.scale.y = float(diameter_m)
        cyl.scale.z = float(bolt.total_length_m)
        if bolt.material_name.strip().lower() == 'cast_iron':
            cyl.color.r = 0.35
            cyl.color.g = 0.50
            cyl.color.b = 0.70
        else:
            cyl.color.r = 0.25
            cyl.color.g = 0.80
            cyl.color.b = 0.95
        cyl.color.a = 0.65
        marker_array.markers.append(cyl)

        label = Marker()
        label.header.frame_id = frame_id
        label.header.stamp = stamp_msg
        label.ns = NS_SIM_BOLTS
        label.id = idx * 2 + 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = float(bolt.x_m)
        label.pose.position.y = float(bolt.y_m)
        label.pose.position.z = float(bolt.z_m + 0.012)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.008
        label.color.r = 0.65
        label.color.g = 0.95
        label.color.b = 1.0
        label.color.a = 0.90
        label.text = f'GT {bolt.size_name}x{bolt.length_mm:.0f}'
        marker_array.markers.append(label)

    return marker_array

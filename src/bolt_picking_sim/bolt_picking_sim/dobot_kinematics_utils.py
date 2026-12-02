"""Dobot Magician の運動学計算・座標変換・軌道生成ロジック（ROS 非依存）."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class JointLimitsDeg:
    """Dobot Magician 各軸の可動範囲 [deg]."""

    axis_1_min_deg: float = -125.0
    axis_1_max_deg: float = 125.0
    axis_2_min_deg: float = -5.0
    axis_2_max_deg: float = 90.0
    axis_3_min_deg: float = -15.0
    axis_3_max_deg: float = 70.0
    axis_4_min_deg: float = -150.0
    axis_4_max_deg: float = 150.0


@dataclass(frozen=True)
class DobotGeometryMm:
    """Dobot Magician のリンク長定義 [mm]."""

    rear_arm_length_mm: float = 135.0
    forearm_length_mm: float = 147.0


def compute_forward_kinematics_mm(
    theta1_deg: float,
    theta2_deg: float,
    theta3_deg: float,
    theta4_deg: float,
    geometry: DobotGeometryMm = DobotGeometryMm(),
) -> list[float]:
    """Dobot 規約の関節角 [deg] から手先位置・姿勢 [x_mm, y_mm, z_mm, r_deg] を計算する."""
    t1_rad = math.radians(theta1_deg)
    t2_rad = math.radians(theta2_deg)
    t3_rad = math.radians(theta3_deg)

    radius_mm = (
        geometry.rear_arm_length_mm * math.sin(t2_rad)
        + geometry.forearm_length_mm * math.cos(t3_rad)
    )
    x_mm = radius_mm * math.cos(t1_rad)
    y_mm = radius_mm * math.sin(t1_rad)
    z_mm = (
        geometry.rear_arm_length_mm * math.cos(t2_rad)
        - geometry.forearm_length_mm * math.sin(t3_rad)
    )
    return [x_mm, y_mm, z_mm, float(theta4_deg)]


def compute_inverse_kinematics_deg(
    x_mm: float,
    y_mm: float,
    z_mm: float,
    r_deg: float,
    geometry: DobotGeometryMm = DobotGeometryMm(),
) -> list[float] | None:
    """
    手先位置・姿勢 [mm, deg] から Dobot 規約の関節角 [deg] を計算する.

    到達不能な目標位置の場合は None を返す。
    """
    l2_mm = geometry.rear_arm_length_mm
    l3_mm = geometry.forearm_length_mm

    r_xy_mm = math.hypot(x_mm, y_mm)
    dist_sq = r_xy_mm * r_xy_mm + z_mm * z_mm
    dist_mm = math.sqrt(dist_sq)
    if dist_mm < 1e-6:
        return None

    cos_psi = (dist_sq + l2_mm * l2_mm - l3_mm * l3_mm) / (2.0 * l2_mm * dist_mm)
    cos_elbow = (dist_sq - l2_mm * l2_mm - l3_mm * l3_mm) / (2.0 * l2_mm * l3_mm)

    if abs(cos_psi) > 1.0 + 1e-9 or abs(cos_elbow) > 1.0 + 1e-9:
        return None

    cos_psi = max(-1.0, min(1.0, cos_psi))
    cos_elbow = max(-1.0, min(1.0, cos_elbow))

    theta1_rad = math.atan2(y_mm, x_mm)
    beta_rad = math.atan2(z_mm, r_xy_mm)
    psi_rad = math.acos(cos_psi)
    elbow_rad = math.acos(cos_elbow)

    theta2_rad = (math.pi / 2.0) - (beta_rad + psi_rad)
    rel_theta3_rad = elbow_rad - (math.pi / 2.0)
    theta3_rad = rel_theta3_rad + theta2_rad

    return [
        math.degrees(theta1_rad),
        math.degrees(theta2_rad),
        math.degrees(theta3_rad),
        float(r_deg),
    ]


def is_within_joint_limits_deg(
    angles_deg: list[float],
    limits: JointLimitsDeg = JointLimitsDeg(),
) -> bool:
    """Dobot 規約の関節角 [deg] が可動範囲内か判定する."""
    if len(angles_deg) != 4:
        return False
    t1, t2, t3, t4 = angles_deg
    return (
        limits.axis_1_min_deg <= t1 <= limits.axis_1_max_deg
        and limits.axis_2_min_deg <= t2 <= limits.axis_2_max_deg
        and limits.axis_3_min_deg <= t3 <= limits.axis_3_max_deg
        and limits.axis_4_min_deg <= t4 <= limits.axis_4_max_deg
    )


def dobot_angles_deg_to_urdf_rad(angles_deg: list[float]) -> dict[str, float]:
    """Dobot 規約関節角 [deg] を URDF 各関節の角度 [rad]（mimic 含む）へ変換する."""
    j1_rad = math.radians(angles_deg[0])
    j2_rad = math.radians(angles_deg[1])
    j3_rad = math.radians(angles_deg[2] - angles_deg[1])
    j4_rad = math.radians(angles_deg[3])
    return {
        'magician_joint_1': j1_rad,
        'magician_joint_2': j2_rad,
        'magician_joint_3': j3_rad,
        'magician_joint_mimic_1': -j2_rad,
        'magician_joint_mimic_2': -j3_rad,
        'magician_joint_4': j4_rad,
    }


def urdf_rad_to_dobot_angles_deg(
    j1_rad: float,
    j2_rad: float,
    j3_rad: float,
    j4_rad: float,
) -> list[float]:
    """URDF 関節角 [rad] を Dobot 規約の関節角 [deg] へ変換する."""
    theta1_deg = math.degrees(j1_rad)
    theta2_deg = math.degrees(j2_rad)
    theta3_deg = math.degrees(j2_rad + j3_rad)
    theta4_deg = math.degrees(j4_rad)
    return [theta1_deg, theta2_deg, theta3_deg, theta4_deg]


def interpolate_joint_trajectory_deg(
    start_angles_deg: list[float],
    target_angles_deg: list[float],
    num_steps: int,
) -> list[list[float]]:
    """関節空間で線形補間したウェイポイント列 [deg] を生成する."""
    steps = max(1, num_steps)
    waypoints: list[list[float]] = []
    for step in range(1, steps + 1):
        ratio = step / steps
        wp = [
            start_angles_deg[i] + ratio * (target_angles_deg[i] - start_angles_deg[i])
            for i in range(4)
        ]
        waypoints.append(wp)
    return waypoints


def interpolate_cartesian_trajectory_deg(
    start_pose_mm: list[float],
    target_pose_mm: list[float],
    num_steps: int,
    geometry: DobotGeometryMm = DobotGeometryMm(),
    limits: JointLimitsDeg = JointLimitsDeg(),
) -> list[list[float]] | None:
    """
    デカルト空間で線形補間し、全経由点の逆運動学 [deg] を計算する.

    いずれかの経由点が可動範囲外または逆運動学解なしの場合は None を返す。
    """
    steps = max(1, num_steps)
    waypoints_deg: list[list[float]] = []
    for step in range(1, steps + 1):
        ratio = step / steps
        pose = [
            start_pose_mm[i] + ratio * (target_pose_mm[i] - start_pose_mm[i])
            for i in range(4)
        ]
        angles_deg = compute_inverse_kinematics_deg(
            pose[0], pose[1], pose[2], pose[3], geometry
        )
        if angles_deg is None or not is_within_joint_limits_deg(angles_deg, limits):
            return None
        waypoints_deg.append(angles_deg)
    return waypoints_deg

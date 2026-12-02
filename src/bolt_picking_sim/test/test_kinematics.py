"""Dobot Magician の運動学・変換・軌道生成ロジックの単体テスト."""

import math

from bolt_picking_sim.dobot_kinematics_utils import (
    compute_forward_kinematics_mm,
    compute_inverse_kinematics_deg,
    dobot_angles_deg_to_urdf_rad,
    interpolate_cartesian_trajectory_deg,
    interpolate_joint_trajectory_deg,
    is_within_joint_limits_deg,
    urdf_rad_to_dobot_angles_deg,
)
import pytest


def test_fk_ik_round_trip() -> None:
    """順運動学と逆運動学が代表的な姿勢で相互に一致することを検証する."""
    test_cases = [
        [0.0, 0.0, 0.0, 0.0],
        [0.0, 30.0, 30.0, 15.0],
        [45.0, 20.0, 40.0, -30.0],
        [-60.0, 50.0, 10.0, 90.0],
    ]
    for angles_deg in test_cases:
        pose_mm = compute_forward_kinematics_mm(*angles_deg)
        solved_deg = compute_inverse_kinematics_deg(*pose_mm)
        assert solved_deg is not None
        for expected, actual in zip(angles_deg, solved_deg):
            assert actual == pytest.approx(expected, abs=1e-4)


def test_ik_unreachable_target_returns_none() -> None:
    """到達不能な目標位置に対して None が返ることを検証する."""
    assert compute_inverse_kinematics_deg(500.0, 0.0, 0.0, 0.0) is None
    assert compute_inverse_kinematics_deg(0.0, 0.0, 0.0, 0.0) is None


def test_dobot_and_urdf_angle_conversion() -> None:
    """Dobot 規約角と URDF 関節角（mimic 含む）の変換が整合することを検証する."""
    angles_deg = [30.0, 40.0, 25.0, -45.0]
    urdf_rad = dobot_angles_deg_to_urdf_rad(angles_deg)

    # link_4 の水平維持: joint_2 + joint_3 + mimic_1 + mimic_2 == 0
    pitch_sum = (
        urdf_rad['magician_joint_2']
        + urdf_rad['magician_joint_3']
        + urdf_rad['magician_joint_mimic_1']
        + urdf_rad['magician_joint_mimic_2']
    )
    assert pitch_sum == pytest.approx(0.0, abs=1e-9)
    assert urdf_rad['magician_joint_3'] == pytest.approx(math.radians(25.0 - 40.0), abs=1e-9)

    restored = urdf_rad_to_dobot_angles_deg(
        urdf_rad['magician_joint_1'],
        urdf_rad['magician_joint_2'],
        urdf_rad['magician_joint_3'],
        urdf_rad['magician_joint_4'],
    )
    for expected, actual in zip(angles_deg, restored):
        assert actual == pytest.approx(expected, abs=1e-6)


def test_joint_limits_validation() -> None:
    """可動範囲の境界チェックが正しく機能することを検証する."""
    assert is_within_joint_limits_deg([0.0, 20.0, 30.0, 0.0]) is True
    assert is_within_joint_limits_deg([130.0, 20.0, 30.0, 0.0]) is False
    assert is_within_joint_limits_deg([0.0, 95.0, 30.0, 0.0]) is False
    assert is_within_joint_limits_deg([0.0, 20.0, 80.0, 0.0]) is False


def test_trajectory_interpolation() -> None:
    """関節補間および直線補間のウェイポイントが正しく生成されることを検証する."""
    joint_wps = interpolate_joint_trajectory_deg([0.0, 0.0, 0.0, 0.0], [20.0, 10.0, 30.0, 40.0], 4)
    assert len(joint_wps) == 4
    assert joint_wps[-1] == pytest.approx([20.0, 10.0, 30.0, 40.0])

    start_pose = compute_forward_kinematics_mm(0.0, 10.0, 10.0, 0.0)
    target_pose = [200.0, 0.0, 100.0, 0.0]
    cart_wps = interpolate_cartesian_trajectory_deg(start_pose, target_pose, 5)
    assert cart_wps is not None
    assert len(cart_wps) == 5
    final_fk = compute_forward_kinematics_mm(*cart_wps[-1])
    assert final_fk == pytest.approx(target_pose, abs=1e-3)

    # 到達不能点を含む場合は None
    assert interpolate_cartesian_trajectory_deg(start_pose, [500.0, 0.0, 100.0, 0.0], 5) is None

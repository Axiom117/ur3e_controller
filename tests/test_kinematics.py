import math
from dataclasses import replace

import pytest

from ur3e_controller.kinematics import (
    TcpParameters,
    UR3E_DH,
    forward_kinematics,
    forward_frames,
    forward_tcp_frame,
    interpolate_pose,
    inverse_kinematics,
)


def _angle_distance(left, right) -> float:
    return max(
        abs(math.atan2(math.sin(a - b), math.cos(a - b)))
        for a, b in zip(left, right)
    )


def test_forward_kinematics_matches_known_ur3e_poses() -> None:
    zero = forward_kinematics((0.0,) * 6)
    assert zero[:3] == pytest.approx((-456.9, -223.15, 66.5), abs=1e-6)
    home = forward_kinematics((0.0, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0))
    assert home[:3] == pytest.approx((0.0, -223.15, 694.1), abs=1e-6)


def test_inverse_kinematics_round_trips_near_seed() -> None:
    joints = (0.2, -1.1, 0.4, -0.8, 0.6, 0.3)
    pose = forward_kinematics(joints)
    solved = inverse_kinematics(pose, seed=joints)
    assert _angle_distance(solved, joints) < 1e-6
    assert forward_kinematics(solved) == pytest.approx(pose, abs=1e-6)


def test_inverse_kinematics_respects_joint_limits_and_rejects_unreachable() -> None:
    joints = (0.2, -1.1, 0.4, -0.8, 0.6, 0.3)
    pose = forward_kinematics(joints)
    limits = [(value - 0.01, value + 0.01) for value in joints]
    solved = inverse_kinematics(pose, seed=joints, joint_limits=limits)
    assert all(low <= value <= high for value, (low, high) in zip(solved, limits))
    with pytest.raises(ValueError, match="unreachable|workspace"):
        inverse_kinematics((2000.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    narrow = [(value - 0.001, value + 0.001) for value in (0.0, -1.0, 0.0, -1.0, 0.0, 0.0)]
    with pytest.raises(ValueError, match="unreachable"):
        inverse_kinematics(pose, seed=joints, joint_limits=narrow)


def test_interpolate_pose_hits_midpoint_and_endpoints() -> None:
    start = forward_kinematics((0.0, -1.2, 0.1, -1.2, 0.0, 0.0))
    end = forward_kinematics((0.3, -1.2, 0.1, -1.2, 0.2, 0.1))
    assert interpolate_pose(start, end, 0.0) == pytest.approx(start, abs=1e-9)
    assert interpolate_pose(start, end, 1.0) == pytest.approx(end, abs=1e-9)
    midpoint = interpolate_pose(start, end, 0.5)
    expected_xyz = tuple((a + b) / 2 for a, b in zip(start[:3], end[:3]))
    assert midpoint[:3] == pytest.approx(expected_xyz, abs=1e-9)


def test_custom_dh_parameters_round_trip_and_validation() -> None:
    custom = replace(UR3E_DH, d=(0.16, 0.0, 0.0, 0.14, 0.09, 0.1))
    joints = (0.2, -1.1, 0.4, -0.8, 0.6, 0.3)
    pose = forward_kinematics(joints, dh=custom)
    assert pose[:3] != pytest.approx(forward_kinematics(joints)[:3], abs=1e-3)
    solved = inverse_kinematics(pose, seed=joints, dh=custom)
    assert _angle_distance(solved, joints) < 1e-6
    assert forward_kinematics(solved, dh=custom) == pytest.approx(pose, abs=1e-6)
    with pytest.raises(ValueError, match="alpha"):
        replace(UR3E_DH, alpha=(0.0,) * 6)
    with pytest.raises(ValueError, match=r"a\[0\]"):
        replace(UR3E_DH, a=(0.01, -0.24365, -0.21325, 0.0, 0.0, 0.0))


def test_forward_tcp_frame_applies_offset_and_rotation() -> None:
    joints = (0.2, -1.1, 0.4, -0.8, 0.6, 0.3)
    flange = forward_frames(joints)[-1]
    offset = (10.0, 20.0, 30.0)
    tcp = TcpParameters(
        name="Tool_flange",
        offset_mm=offset,
        rotation_deg=(0.0, 0.0, 90.0),
    )
    frame = forward_tcp_frame(joints, tcp=tcp)
    expected_position = [
        flange[row][3] + sum(
            flange[row][col] * offset[col] / 1000.0 for col in range(3)
        )
        for row in range(3)
    ]
    assert [frame[row][3] for row in range(3)] == pytest.approx(expected_position, abs=1e-9)
    assert [frame[row][0] for row in range(3)] == pytest.approx(
        [flange[row][1] for row in range(3)], abs=1e-9
    )
    assert [frame[row][2] for row in range(3)] == pytest.approx(
        [flange[row][2] for row in range(3)], abs=1e-9
    )


def test_kinematics_applies_configured_tcp_to_pose_and_ik() -> None:
    joints = (0.2, -1.1, 0.4, -0.8, 0.6, 0.3)
    tcp = TcpParameters(
        name="embryo_frame",
        offset_mm=(10.0, 20.0, 50.0),
        rotation_deg=(0.0, 0.0, 90.0),
    )
    flange_pose = forward_kinematics(joints)
    tcp_pose = forward_kinematics(joints, tcp=tcp)
    assert tcp_pose != pytest.approx(flange_pose, abs=1e-3)
    solved = inverse_kinematics(tcp_pose, seed=joints, tcp=tcp)
    assert _angle_distance(solved, joints) < 1e-6
    assert forward_kinematics(solved, tcp=tcp) == pytest.approx(tcp_pose, abs=1e-6)

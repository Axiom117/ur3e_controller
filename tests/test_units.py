from ur3e_controller.units import pose_from_ur, pose_to_ur


def test_cartesian_units_are_mm_except_at_the_ur_boundary() -> None:
    mm_pose = (100.0, -250.0, 300.0, 0.1, -0.2, 0.3)
    assert pose_to_ur(mm_pose) == [0.1, -0.25, 0.3, 0.1, -0.2, 0.3]
    assert pose_from_ur(pose_to_ur(mm_pose)) == mm_pose

import math
import sys
import threading
import types
import time
from dataclasses import replace
from functools import partial

import pytest

from ur3e_controller.backends.mock import create_backend
from ur3e_controller.config import Config
from ur3e_controller.core.controller import Ur3eController
from ur3e_controller.errors import HardwareError
from ur3e_controller.kinematics import TcpParameters, UR3E_DH, forward_kinematics
from ur3e_controller.core.script import JointStep, MotionScript, ServoStep, TcpStep


def test_stop_is_idempotent_after_failed_start() -> None:
    controller = Ur3eController(Config())
    controller.stop()
    controller.stop()


def test_motion_requires_explicit_enable() -> None:
    with Ur3eController(Config()) as controller:
        with pytest.raises(HardwareError, match="enable the servos"):
            controller.run_script(MotionScript((JointStep((0.0,) * 6, 0.1, 0.2),)))


def test_requested_stop_prevents_subsequent_steps() -> None:
    with Ur3eController(Config()) as controller:
        controller.run_script(MotionScript((ServoStep(True),)))
        controller.request_stop()
        with pytest.raises(HardwareError, match="stop requested"):
            controller.run_script(MotionScript((JointStep((0.0,) * 6, 0.1, 0.2),)))


def test_no_kernel_or_superproject_import_is_required() -> None:
    import ur3e_controller
    assert "kernel" not in ur3e_controller.__dict__


def test_mock_motion_keeps_joints_and_tcp_pose_consistent() -> None:
    joints = (0.2, -1.1, 0.4, -0.8, 0.6, 0.3)
    tcp = (100.0, -200.0, 300.0, 0.0, 0.0, 0.0)
    script = MotionScript((
        ServoStep(True),
        JointStep(joints, 0.5, 1.0),
        TcpStep(tcp, 100.0, 250.0),
    ))
    with Ur3eController(Config()) as controller:
        controller.run_script(script)
        snapshot = controller.snapshot()
    assert snapshot.tcp_pose_mm == pytest.approx(tcp, abs=1e-6)
    assert forward_kinematics(snapshot.joints_rad) == pytest.approx(tcp, abs=1e-6)


def test_mock_realtime_interpolates_and_stops_mid_motion() -> None:
    target = (1.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    result: dict[str, BaseException] = {}

    with Ur3eController(replace(Config(), mock_realtime=True)) as controller:
        def run_script() -> None:
            try:
                controller.run_script(MotionScript((
                    ServoStep(True),
                    JointStep(target, 0.1, 0.2),
                )))
            except BaseException as exc:
                result["error"] = exc

        worker = threading.Thread(target=run_script, daemon=True)
        worker.start()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and controller.snapshot().joints_rad[0] <= 0.0:
            time.sleep(0.01)
        moving_snapshot = controller.snapshot()
        assert moving_snapshot.moving
        assert 0.0 < moving_snapshot.joints_rad[0] < target[0]

        started = time.monotonic()
        controller.request_stop()
        worker.join(timeout=2.0)
        assert not worker.is_alive()
        assert time.monotonic() - started < 1.0
        assert isinstance(result.get("error"), HardwareError)
        assert "stop requested" in str(result["error"])
        stopped_snapshot = controller.snapshot()
        assert not stopped_snapshot.moving
        assert 0.0 < stopped_snapshot.joints_rad[0] < target[0]
        assert math.isclose(
            stopped_snapshot.tcp_pose_mm[0],
            forward_kinematics(stopped_snapshot.joints_rad)[0],
            abs_tol=1e-6,
        )


def test_mock_backend_starts_from_initial_joints() -> None:
    initial = (0.4, -0.3, 0.2, -0.1, 0.5, -0.2)
    factory = partial(create_backend, initial_joints=initial)
    with Ur3eController(Config(), backend_factory=factory) as controller:
        snapshot = controller.snapshot()
    assert snapshot.joints_rad == initial
    assert snapshot.tcp_pose_mm == pytest.approx(forward_kinematics(initial))


def test_mock_backend_uses_configured_dh_parameters() -> None:
    dh = replace(UR3E_DH, d=(0.16, 0.0, 0.0, 0.13105, 0.08535, 0.0921))
    config = replace(Config(), dh=dh)
    joints = (0.2, -1.1, 0.4, -0.8, 0.6, 0.3)
    with Ur3eController(config) as controller:
        controller.run_script(MotionScript((
            ServoStep(True),
            JointStep(joints, 0.5, 1.0),
        )))
        snapshot = controller.snapshot()
    assert snapshot.tcp_pose_mm == pytest.approx(forward_kinematics(joints, dh=dh), abs=1e-6)
    assert snapshot.tcp_pose_mm[:3] != pytest.approx(forward_kinematics(joints)[:3], abs=1e-3)


def test_mock_move_tcp_uses_configured_tcp() -> None:
    tcp = TcpParameters(name="embryo_frame", offset_mm=(0.0, 0.0, 50.0))
    config = replace(Config(), tcp=tcp)
    target = (100.0, -200.0, 300.0, 0.0, 0.0, 0.0)
    script = MotionScript((
        ServoStep(True),
        TcpStep(target, 100.0, 250.0),
    ))
    with Ur3eController(config) as controller:
        controller.run_script(script)
        snapshot = controller.snapshot()
    assert snapshot.tcp_pose_mm == pytest.approx(target, abs=1e-6)
    assert forward_kinematics(snapshot.joints_rad, tcp=tcp) == pytest.approx(target, abs=1e-6)
    flange = forward_kinematics(snapshot.joints_rad)
    assert math.dist(flange[:3], target[:3]) == pytest.approx(50.0, abs=1e-6)


def test_rtde_sets_configured_tcp_offset(monkeypatch) -> None:
    from ur3e_controller.backends.rtde import RtdeRobot

    control_offsets: list[list[float]] = []

    class FakeControl:
        def __init__(self, host: str) -> None:
            self.host = host

        def setTcp(self, offset: list[float]) -> bool:
            control_offsets.append(offset)
            return True

        def disconnect(self) -> None:
            return None

    class FakeReceive:
        def __init__(self, host: str) -> None:
            self.host = host

        def getActualQ(self) -> list[float]:
            return [0.0] * 6

        def getActualTCPPose(self) -> list[float]:
            return [0.0] * 6

        def disconnect(self) -> None:
            return None

    monkeypatch.setitem(sys.modules, "rtde_control", types.SimpleNamespace(RTDEControlInterface=FakeControl))
    monkeypatch.setitem(sys.modules, "rtde_receive", types.SimpleNamespace(RTDEReceiveInterface=FakeReceive))

    tcp = TcpParameters(
        name="embryo_frame",
        offset_mm=(10.0, 20.0, 50.0),
        rotation_deg=(0.0, 0.0, 90.0),
    )
    robot = RtdeRobot(replace(Config(), tcp=tcp))
    robot.connect()
    try:
        assert control_offsets == [
            pytest.approx([0.01, 0.02, 0.05, 0.0, 0.0, math.pi / 2.0], abs=1e-9)
        ]
    finally:
        robot.disconnect()

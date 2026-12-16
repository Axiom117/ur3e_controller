from __future__ import annotations

import math
import threading
from typing import Any

from .base import RobotBackend, RobotSnapshot
from ..config import Config
from ..errors import HardwareError
from ..units import Joints, PoseMm, joints, pose_from_ur, pose_to_ur


class RtdeRobot:
    """UR vendor API adapter. It is imported lazily on Windows only.

    This module is not hardware-verified on macOS. All public Cartesian values
    are mm + rotation-vector radians; only this class converts translation to m.
    """

    def __init__(self, config: Config, *, read_only: bool = False) -> None:
        self.config = config
        self._read_only = read_only
        self._control: Any = None
        self._receive: Any = None
        self._lock = threading.Lock()
        self._enabled = False

    def connect(self) -> None:
        try:
            import rtde_receive
            if not self._read_only:
                import rtde_control
        except ImportError as exc:
            raise HardwareError(
                "RTDE backend requires the 'rtde' extra and ur_rtde binary wheels; "
                "install with 'uv sync --extra rtde' on Windows"
            ) from exc
        try:
            if self._read_only:
                self._receive = rtde_receive.RTDEReceiveInterface(
                    self.config.host, self.config.state_rate_hz
                )
            else:
                self._control = rtde_control.RTDEControlInterface(self.config.host)
                tcp = self.config.tcp
                tcp_offset = [
                    tcp.offset_mm[0] / 1000.0,
                    tcp.offset_mm[1] / 1000.0,
                    tcp.offset_mm[2] / 1000.0,
                    math.radians(tcp.rotation_deg[0]),
                    math.radians(tcp.rotation_deg[1]),
                    math.radians(tcp.rotation_deg[2]),
                ]
                if self._control.setTcp(tcp_offset) is False:
                    raise HardwareError(f"UR3e rejected TCP offset '{tcp.name}'")
                self._receive = rtde_receive.RTDEReceiveInterface(self.config.host)
            self._receive.getActualQ()
            self._receive.getActualTCPPose()
        except Exception as exc:
            self.disconnect()
            raise HardwareError(f"cannot connect to UR3e at {self.config.host}: {exc}") from exc

    def disconnect(self) -> None:
        control, self._control = self._control, None
        receive, self._receive = self._receive, None
        self._enabled = False
        for interface in (control, receive):
            if interface is not None:
                try:
                    interface.disconnect()
                except Exception:
                    pass

    def set_servo_enabled(self, enabled: bool) -> None:
        # RTDE is not the robot power/safety interface. Never bypass protective stops.
        self._require_control()
        self._enabled = enabled
        if not enabled:
            self.stop_motion()

    def move_joints(self, target: Joints, speed_rad_s: float, acceleration_rad_s2: float) -> None:
        self._require_motion()
        if not self._control.moveJ(list(target), speed_rad_s, acceleration_rad_s2):
            raise HardwareError("UR3e rejected the joint motion")

    def move_tcp(self, target: PoseMm, speed_mm_s: float, acceleration_mm_s2: float) -> None:
        self._require_motion()
        if not self._control.moveL(pose_to_ur(target), speed_mm_s / 1000.0, acceleration_mm_s2 / 1000.0):
            raise HardwareError("UR3e rejected the Cartesian motion")

    def stop_motion(self) -> None:
        control = self._control
        if control is not None:
            control.stopJ(self.config.limits.max_joint_acceleration_rad_s2)
            control.stopL(self.config.limits.max_tcp_acceleration_mm_s2 / 1000.0)

    def emergency_stop(self) -> None:
        # Deliberately no remote protective-stop reset or power-off automation.
        self.stop_motion()
        self._enabled = False

    def snapshot(self) -> RobotSnapshot:
        with self._lock:
            if self._receive is None:
                raise HardwareError("RTDE receiver is not connected")
            try:
                q = joints(self._receive.getActualQ())
                pose = pose_from_ur(self._receive.getActualTCPPose())
                mode = int(self._receive.getRobotMode())
                safety = int(self._receive.getSafetyMode())
                detail = self.status_detail()
            except Exception as exc:
                raise HardwareError(f"RTDE feedback failed: {exc}") from exc
        # Normal/reduced safety modes can still be stationary or protective-stopped.
        # Before real motion, verify robot mode, safety mode and MOVING against
        # the installed PolyScope RTDE guide; never infer motion from program state.
        powered = mode == 7  # RUNNING in the UR robot-mode enumeration.
        moving = False
        faulted = mode != 7 or safety not in (1, 2)
        return RobotSnapshot(q, pose, self._enabled and powered, moving, faulted, True, detail)

    def status_detail(self) -> str:
        if self._receive is None:
            return "RTDE disconnected"
        return (
            f"robot_mode={self._receive.getRobotMode()}, "
            f"safety_mode={self._receive.getSafetyMode()}, "
            f"runtime_state={self._receive.getRuntimeState()}"
        )

    def _require_control(self) -> None:
        if self._control is None:
            raise HardwareError("RTDE controller is not connected")

    def _require_motion(self) -> None:
        self._require_control()
        if not self._enabled:
            raise HardwareError("RTDE motion gate is disabled")


def create_backend(config: Config) -> RobotBackend:
    return RtdeRobot(config)


def create_read_only_backend(config: Config) -> RobotBackend:
    return RtdeRobot(config, read_only=True)

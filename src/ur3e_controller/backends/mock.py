from __future__ import annotations

import math
import threading
import time

from .base import RobotBackend, RobotSnapshot
from ..config import Config
from ..errors import HardwareError
from ..kinematics import forward_kinematics, interpolate_pose, inverse_kinematics
from ..units import Joints, PoseMm, joints


class MockRobot:
    """Deterministic backend for tests, dry runs and a hardware-free CLI."""

    _TICK_S = 0.01

    def __init__(self, config: Config, *, initial_joints: Joints | None = None) -> None:
        self._config = config
        self._dh = config.dh
        self._tcp = config.tcp
        self._lock = threading.Lock()
        self._joints: Joints = joints(initial_joints) if initial_joints is not None else (0.0,) * 6
        self._pose: PoseMm = forward_kinematics(self._joints, dh=self._dh, tcp=self._tcp)
        self._enabled = False
        self._connected = False
        self._stopped = False
        self._fault: str | None = None
        self._moving = False
        self._abort = threading.Event()

    def connect(self) -> None:
        with self._lock:
            self._connected = True
            self._abort.clear()

    def disconnect(self) -> None:
        with self._lock:
            self._connected = False
            self._abort.set()

    def set_servo_enabled(self, enabled: bool) -> None:
        with self._lock:
            if not self._connected or self._fault is not None:
                raise HardwareError(self.status_detail())
            self._enabled = enabled
            self._stopped = not enabled
            if enabled:
                self._abort.clear()
            else:
                self._abort.set()

    def move_joints(self, target: Joints, speed_rad_s: float, acceleration_rad_s2: float) -> None:
        target_joints = joints(target)
        with self._lock:
            self._require_ready()
            start_joints = self._joints
            distance = max(abs(a - b) for a, b in zip(start_joints, target_joints))
        duration = distance / speed_rad_s if distance > 0.0 else 0.0
        if not self._config.mock_realtime or duration <= 0.0:
            with self._lock:
                self._require_ready()
                self._joints = target_joints
                self._pose = forward_kinematics(target_joints, dh=self._dh, tcp=self._tcp)
            return

        self._set_moving(True)
        try:
            started = time.monotonic()
            while True:
                elapsed = time.monotonic() - started
                fraction = min(1.0, elapsed / duration)
                interpolated = joints(tuple(
                    start + (end - start) * fraction
                    for start, end in zip(start_joints, target_joints)
                ))
                pose = forward_kinematics(interpolated, dh=self._dh, tcp=self._tcp)
                with self._lock:
                    if self._abort.is_set():
                        raise self._abort_error_locked()
                    self._require_ready()
                    self._joints = interpolated
                    self._pose = pose
                if fraction >= 1.0:
                    break
                if self._wait_tick(duration - elapsed):
                    raise self._abort_error()
        finally:
            self._set_moving(False)

    def move_tcp(self, target: PoseMm, speed_mm_s: float, acceleration_mm_s2: float) -> None:
        target_pose: PoseMm = tuple(float(value) for value in target)  # type: ignore[assignment]
        bounds = self._config.limits.joint_bounds()
        with self._lock:
            self._require_ready()
            start_pose = self._pose
            start_joints = self._joints
            distance = math.dist(start_pose[:3], target_pose[:3])
        duration = distance / speed_mm_s if distance > 0.0 else 0.0
        try:
            target_joints = inverse_kinematics(
                target_pose, seed=start_joints, joint_limits=bounds, dh=self._dh, tcp=self._tcp
            )
        except ValueError as exc:
            raise HardwareError(f"mock Cartesian target is unreachable: {exc}") from exc
        if not self._config.mock_realtime or duration <= 0.0:
            with self._lock:
                self._require_ready()
                self._pose = target_pose
                self._joints = target_joints
            return

        self._set_moving(True)
        try:
            started = time.monotonic()
            current_joints = start_joints
            while True:
                elapsed = time.monotonic() - started
                fraction = min(1.0, elapsed / duration)
                interpolated_pose = interpolate_pose(start_pose, target_pose, fraction)
                try:
                    interpolated_joints = inverse_kinematics(
                        interpolated_pose, seed=current_joints, joint_limits=bounds, dh=self._dh,
                        tcp=self._tcp,
                    )
                except ValueError as exc:
                    raise HardwareError(
                        f"mock Cartesian path is unreachable: {exc}"
                    ) from exc
                pose = target_pose if fraction >= 1.0 else interpolated_pose
                with self._lock:
                    if self._abort.is_set():
                        raise self._abort_error_locked()
                    self._require_ready()
                    self._pose = pose
                    self._joints = interpolated_joints
                current_joints = interpolated_joints
                if fraction >= 1.0:
                    break
                if self._wait_tick(duration - elapsed):
                    raise self._abort_error()
        finally:
            self._set_moving(False)

    def _set_moving(self, moving: bool) -> None:
        with self._lock:
            self._moving = moving

    def _wait_tick(self, remaining: float) -> bool:
        timeout = min(self._TICK_S, max(0.0, remaining))
        return self._abort.wait(timeout)

    def _abort_error(self) -> HardwareError:
        with self._lock:
            return self._abort_error_locked()

    def _abort_error_locked(self) -> HardwareError:
        if self._fault is not None:
            return HardwareError(self._fault)
        return HardwareError("mock motion interrupted by stop request")

    def stop_motion(self) -> None:
        with self._lock:
            self._stopped = True
            self._abort.set()

    def emergency_stop(self) -> None:
        with self._lock:
            self._stopped = True
            self._enabled = False
            self._abort.set()
            self._fault = "emergency stop requested; reset the backend before further motion"

    def snapshot(self) -> RobotSnapshot:
        with self._lock:
            return RobotSnapshot(
                joints_rad=self._joints,
                tcp_pose_mm=self._pose,
                servo_enabled=self._enabled,
                moving=self._moving,
                limit_or_estop=not self._connected or self._stopped or self._fault is not None,
                connected=self._connected,
                detail=self.status_detail(),
            )

    def status_detail(self) -> str:
        return self._fault or ("mock connected" if self._connected else "mock disconnected")

    def _require_ready(self) -> None:
        if not self._connected or not self._enabled or self._stopped:
            raise HardwareError(self.status_detail() if self._fault else "mock robot is not connected and enabled")


def create_backend(config: Config, *, initial_joints: Joints | None = None) -> RobotBackend:
    return MockRobot(config, initial_joints=initial_joints)

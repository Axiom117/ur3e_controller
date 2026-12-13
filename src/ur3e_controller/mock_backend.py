from __future__ import annotations

import math
import threading
import time

from .backend import RobotBackend, RobotSnapshot
from .config import Config
from .errors import HardwareError
from .units import Joints, PoseMm, joints


class MockRobot:
    """Deterministic backend for tests, dry runs and a hardware-free CLI."""

    def __init__(self, config: Config) -> None:
        self._config = config
        self._lock = threading.Lock()
        self._joints: Joints = (0.0,) * 6
        self._pose: PoseMm = (0.0, 0.0, 300.0, 0.0, 0.0, 0.0)
        self._enabled = False
        self._connected = False
        self._stopped = False
        self._fault: str | None = None
        self._moving = False

    def connect(self) -> None:
        self._connected = True

    def disconnect(self) -> None:
        self._connected = False

    def set_servo_enabled(self, enabled: bool) -> None:
        if not self._connected or self._fault is not None:
            raise HardwareError(self.status_detail())
        self._enabled = enabled
        self._stopped = not enabled

    def move_joints(self, target: Joints, speed_rad_s: float, acceleration_rad_s2: float) -> None:
        with self._lock:
            self._require_ready()
            distance = max(abs(a - b) for a, b in zip(self._joints, target))
            duration = distance / speed_rad_s
        self._moving = True
        try:
            self._wait_motion(duration)
            with self._lock:
                self._require_ready()
                self._joints = joints(target)
        finally:
            self._moving = False

    def move_tcp(self, target: PoseMm, speed_mm_s: float, acceleration_mm_s2: float) -> None:
        with self._lock:
            self._require_ready()
            distance = math.dist(self._pose[:3], target[:3])
            duration = distance / speed_mm_s
        self._moving = True
        try:
            self._wait_motion(duration)
            with self._lock:
                self._require_ready()
                self._pose = target
        finally:
            self._moving = False

    def _wait_motion(self, duration: float) -> None:
        if self._config.mock_realtime:
            time.sleep(min(duration, self._config.command_timeout_s))

    def stop_motion(self) -> None:
        with self._lock:
            self._stopped = True

    def emergency_stop(self) -> None:
        with self._lock:
            self._stopped = True
            self._enabled = False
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


def create_backend(config: Config) -> RobotBackend:
    return MockRobot(config)

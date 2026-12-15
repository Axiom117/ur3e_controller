from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from mrex_contracts import ManipulatorState, ManipulatorStateFlags
from mrex_contracts.frames import DeviceId

from ..config import Config
from ..units import Joints, PoseMm, joints


@dataclass(frozen=True, slots=True)
class RobotSnapshot:
    joints_rad: Joints
    tcp_pose_mm: PoseMm
    servo_enabled: bool
    moving: bool
    limit_or_estop: bool
    connected: bool
    detail: str = ""


class RobotBackend(Protocol):
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def set_servo_enabled(self, enabled: bool) -> None: ...
    def move_joints(self, target: Joints, speed_rad_s: float, acceleration_rad_s2: float) -> None: ...
    def move_tcp(self, target: PoseMm, speed_mm_s: float, acceleration_mm_s2: float) -> None: ...
    def stop_motion(self) -> None: ...
    def emergency_stop(self) -> None: ...
    def snapshot(self) -> RobotSnapshot: ...
    def status_detail(self) -> str: ...


@runtime_checkable
class BackendFactory(Protocol):
    def __call__(self, config: Config) -> RobotBackend: ...


def snapshot_to_frame(snapshot: RobotSnapshot, *, seq: int, timestamp_ns: int) -> ManipulatorState:
    """The only construction point for UR3e state frames."""
    flags = ManipulatorStateFlags.NONE
    if snapshot.servo_enabled:
        flags |= ManipulatorStateFlags.SERVO_ENABLED
    if snapshot.moving:
        flags |= ManipulatorStateFlags.MOVING
    if snapshot.limit_or_estop:
        flags |= ManipulatorStateFlags.LIMIT_OR_ESTOP
    return ManipulatorState(
        timestamp_ns=timestamp_ns,
        joint_positions=joints(snapshot.joints_rad),
        seq=seq,
        device_id=DeviceId.UR3E,
        state_flags=int(flags),
    )

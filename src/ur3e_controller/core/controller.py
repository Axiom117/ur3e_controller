from __future__ import annotations

import threading
import time
from collections.abc import Callable

from mrex_contracts import HealthStatus, ManipulatorState

from ..backends.base import BackendFactory, RobotBackend, RobotSnapshot, snapshot_to_frame
from ..config import Config
from ..errors import HardwareError, Ur3eError
from .safety import SafetyGate
from .script import JointStep, MotionScript, ServoStep, TcpStep
from ..state.mirror import LatestFramePublisher, StateMirror


def _endpoint_in_use(exc: BaseException) -> bool:
    try:
        import zmq
    except ImportError:
        return False
    return isinstance(exc, zmq.ZMQError) and exc.errno == zmq.EADDRINUSE


class Ur3eController:
    """Standalone executor; construction never touches hardware or starts threads."""

    def __init__(
        self,
        config: Config,
        *,
        backend_factory: BackendFactory | None = None,
        allow_external_state_publisher: bool = True,
    ) -> None:
        self.config = config
        self._allow_external_state_publisher = allow_external_state_publisher
        self.safety = SafetyGate(config.limits)
        if backend_factory is not None:
            self._factory = backend_factory
        elif config.backend == "rtde":
            from ..backends.rtde import create_backend
            self._factory = create_backend
        else:
            from ..backends.mock import create_backend
            self._factory = create_backend
        self._backend: RobotBackend | None = None
        self._mirror: StateMirror | None = None
        self._external_state_publisher = False
        self._moving = False
        self._motion_lock = threading.Lock()
        self._stop_requested = threading.Event()
        self._control_lock = threading.RLock()
        self._enabled = False
        self._last_error: Ur3eError | None = None

    def start(self) -> None:
        if self._backend is not None:
            raise HardwareError("controller is already started")
        backend = self._factory(self.config)
        self._external_state_publisher = False
        try:
            backend.connect()
            self._backend = backend
            if self.config.state_publish_endpoint:
                try:
                    publisher = LatestFramePublisher(self.config.state_publish_endpoint)
                except Exception as exc:
                    if not _endpoint_in_use(exc):
                        raise
                    if not self._allow_external_state_publisher:
                        raise HardwareError(
                            f"state endpoint {self.config.state_publish_endpoint} is already in use; "
                            "stop the external publisher (e.g. ur3e monitor) before running a dry run"
                        ) from exc
                    self._external_state_publisher = True
                else:
                    try:
                        self._mirror = StateMirror(backend, publisher, self.config.state_rate_hz)
                        self._mirror.start()
                    except Exception:
                        publisher.close()
                        raise
        except Exception:
            backend.disconnect()
            self._backend = None
            self._mirror = None
            self._external_state_publisher = False
            raise

    @property
    def uses_external_state_publisher(self) -> bool:
        return self._external_state_publisher

    def run_script(self, script: MotionScript, *, on_step: Callable[[int, object], None] | None = None) -> None:
        with self._motion_lock:
            if self._stop_requested.is_set():
                raise HardwareError("stop requested; restart the controller before another script")
            for index, step in enumerate(script.steps, 1):
                if self._stop_requested.is_set():
                    raise HardwareError("stop requested; restart the controller before another script")
                if not isinstance(step, ServoStep):
                    self._check_motion_allowed()
                if on_step is not None:
                    on_step(index, step)
                try:
                    self._moving = not isinstance(step, ServoStep)
                    if isinstance(step, ServoStep):
                        self.set_servo_enabled(step.enabled)
                    elif isinstance(step, JointStep):
                        target = self.safety.joints(step.target)
                        self.safety.joint_motion(step.speed_rad_s, step.acceleration_rad_s2)
                        self._require_backend().move_joints(
                            target, step.speed_rad_s, step.acceleration_rad_s2
                        )
                    elif isinstance(step, TcpStep):
                        target = self.safety.pose(step.target)
                        self.safety.tcp_motion(step.speed_mm_s, step.acceleration_mm_s2)
                        self._require_backend().move_tcp(
                            target, step.speed_mm_s, step.acceleration_mm_s2
                        )
                    self._sleep_or_stop(step.dwell_s if not isinstance(step, ServoStep) else 0.0)
                except Exception as exc:
                    error: Ur3eError
                    if self._stop_requested.is_set():
                        error = HardwareError("stop requested; motion did not complete")
                    elif isinstance(exc, Ur3eError):
                        error = exc
                    else:
                        error = HardwareError(f"backend step failed: {exc}")
                    self._last_error = error
                    raise error from exc
                finally:
                    self._moving = False

    def set_servo_enabled(self, enabled: bool) -> None:
        if self._stop_requested.is_set():
            raise HardwareError("stop requested; restart the controller before changing servo state")
        self._require_backend().set_servo_enabled(enabled)
        self._enabled = enabled

    def request_stop(self) -> None:
        """Callable from another thread or a Ctrl+C handler."""
        self._stop_requested.set()
        with self._control_lock:
            if self._backend is not None:
                self._backend.stop_motion()

    def emergency_stop(self) -> None:
        self._stop_requested.set()
        with self._control_lock:
            self._enabled = False
            if self._backend is not None:
                self._backend.emergency_stop()

    def _check_motion_allowed(self) -> None:
        if self._stop_requested.is_set():
            raise HardwareError("stop requested; restart the controller before another script")
        self._require_backend()
        if not self._enabled:
            raise HardwareError("enable the servos before executing a motion step")

    def _sleep_or_stop(self, duration: float) -> None:
        if self._stop_requested.wait(duration):
            raise HardwareError("stop requested during dwell")

    def _require_backend(self) -> RobotBackend:
        if self._backend is None:
            raise HardwareError("controller is not started")
        return self._backend

    def snapshot(self) -> RobotSnapshot:
        snapshot = self._require_backend().snapshot()
        from dataclasses import replace
        return replace(snapshot, moving=snapshot.moving or self._moving)

    def state_frame(self) -> ManipulatorState:
        return snapshot_to_frame(self.snapshot(), seq=0, timestamp_ns=time.monotonic_ns())

    def health_check(self) -> HealthStatus:
        if self._last_error is not None:
            return HealthStatus.faulted(type(self._last_error).__name__, str(self._last_error))
        if self._backend is None:
            return HealthStatus.faulted("DISCONNECTED", "controller is not started or connected")
        try:
            snapshot = self._backend.snapshot()
        except Ur3eError as exc:
            return HealthStatus.faulted("FEEDBACK", str(exc))
        if not snapshot.connected:
            return HealthStatus.faulted("DISCONNECTED", snapshot.detail)
        if snapshot.limit_or_estop:
            return HealthStatus.faulted("SAFETY_STOP", snapshot.detail)
        return HealthStatus.ok()

    def stop(self) -> None:
        """Idempotent cleanup; safe after a partially failed start."""
        self._stop_requested.set()
        with self._control_lock:
            backend, self._backend = self._backend, None
            mirror, self._mirror = self._mirror, None
            self._external_state_publisher = False
        try:
            if mirror is not None:
                mirror.stop()
        finally:
            if backend is not None:
                try:
                    if self._enabled and self.config.disable_servos_on_stop:
                        backend.set_servo_enabled(False)
                finally:
                    self._enabled = False
                    backend.disconnect()

    def __enter__(self) -> Ur3eController:
        self.start()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        self.stop()

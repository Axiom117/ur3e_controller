from __future__ import annotations

import threading
import time
from collections.abc import Callable
from typing import Protocol

from mrex_contracts import ManipulatorState

from ..backends.base import RobotBackend, snapshot_to_frame


class FramePublisher(Protocol):
    def publish(self, frame: ManipulatorState) -> None: ...
    def close(self) -> None: ...


STATE_TOPIC = b"manipulator/ur3e"
STATE_TOPIC_SIZE = 16
STATE_WIRE_SIZE = STATE_TOPIC_SIZE + ManipulatorState.SIZE


def read_latest_state(endpoint: str, *, timeout_s: float = 0.5) -> ManipulatorState | None:
    """Read the latest frame from an existing state publisher, if one is active."""
    if timeout_s <= 0:
        raise ValueError("timeout must be positive")
    import zmq

    context = zmq.Context()
    socket = context.socket(zmq.SUB)
    try:
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.CONFLATE, 1)
        socket.setsockopt(zmq.RCVTIMEO, max(1, round(timeout_s * 1000)))
        socket.setsockopt(zmq.SUBSCRIBE, STATE_TOPIC)
        socket.connect(endpoint)
        try:
            message = socket.recv()
        except zmq.Again:
            return None
    finally:
        socket.close(linger=0)
        context.term()
    if len(message) != STATE_WIRE_SIZE:
        return None
    topic = bytes(message[:STATE_TOPIC_SIZE]).rstrip(b"\0")
    if topic != STATE_TOPIC:
        return None
    return ManipulatorState.from_bytes(message[STATE_TOPIC_SIZE:])


class LatestFramePublisher:
    """Publish one-part messages so CONFLATE can keep the complete latest frame."""

    def __init__(self, endpoint: str, topic: bytes = STATE_TOPIC) -> None:
        import zmq

        if len(topic) > STATE_TOPIC_SIZE:
            raise ValueError(f"state topic must fit in {STATE_TOPIC_SIZE} bytes")
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.PUB)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.SNDHWM, 1)
        self._socket.bind(endpoint)
        self._topic = topic
        self._lock = threading.Lock()
        self._closed = False

    def publish(self, frame: ManipulatorState) -> None:
        payload = self._topic.ljust(STATE_TOPIC_SIZE, b"\0") + frame.to_bytes()
        if len(payload) != STATE_WIRE_SIZE:
            raise AssertionError("UR3e state wire message must be exactly 80 bytes")
        with self._lock:
            if not self._closed:
                self._socket.send(payload)

    def close(self) -> None:
        with self._lock:
            if not self._closed:
                self._closed = True
                self._socket.close()
                self._context.term()


class StateMirror:
    """Publish snapshots at a bounded local rate, independently of motion."""

    def __init__(self, backend: RobotBackend, publisher: FramePublisher, rate_hz: float) -> None:
        if rate_hz <= 0:
            raise ValueError("state rate must be positive")
        self._backend = backend
        self._publisher = publisher
        self._period_s = 1.0 / rate_hz
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sequence = 0

    def publish_once(self) -> ManipulatorState:
        self._sequence += 1
        frame = snapshot_to_frame(
            self._backend.snapshot(), seq=self._sequence, timestamp_ns=time.monotonic_ns()
        )
        self._publisher.publish(frame)
        return frame

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="ur3e-state-mirror", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                self.publish_once()
            except Exception:
                # The backend's next health report owns error reporting.
                pass
            self._stop.wait(max(0.0, self._period_s - (time.monotonic() - started)))

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            if self._thread.is_alive():
                raise RuntimeError("state mirror thread did not stop")
            self._thread = None
        self._publisher.close()

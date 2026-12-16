from __future__ import annotations

import threading

from ..backends.base import BackendFactory, RobotBackend
from ..config import Config
from ..errors import ConfigurationError, HardwareError
from .mirror import LatestFramePublisher, StateMirror


class StateMonitor:
    """Long-running, read-only state mirror publisher (digital twin)."""

    def __init__(self, config: Config, *, backend_factory: BackendFactory | None = None) -> None:
        self.config = config
        if backend_factory is not None:
            self._factory = backend_factory
        elif config.backend == "rtde":
            from ..backends.rtde import create_read_only_backend
            self._factory = create_read_only_backend
        else:
            from ..backends.mock import create_backend
            self._factory = create_backend
        self._backend: RobotBackend | None = None
        self._mirror: StateMirror | None = None
        self._stop = threading.Event()

    def start(self) -> None:
        if self._backend is not None:
            raise HardwareError("state monitor is already started")
        if not self.config.state_publish_endpoint:
            raise ConfigurationError("state monitor requires a non-null state_publish_endpoint")
        backend = self._factory(self.config)
        publisher = None
        try:
            backend.connect()
            publisher = LatestFramePublisher(self.config.state_publish_endpoint)
            mirror = StateMirror(backend, publisher, self.config.state_rate_hz)
            mirror.start()
        except Exception:
            if publisher is not None:
                publisher.close()
            backend.disconnect()
            raise
        self._backend = backend
        self._mirror = mirror
        self._stop.clear()

    def wait(self, stop_event: threading.Event | None = None) -> None:
        event = stop_event if stop_event is not None else self._stop
        while not event.wait(1.0):
            pass

    def stop(self) -> None:
        self._stop.set()
        mirror, self._mirror = self._mirror, None
        backend, self._backend = self._backend, None
        try:
            if mirror is not None:
                mirror.stop()
        finally:
            if backend is not None:
                backend.disconnect()

    def __enter__(self) -> StateMonitor:
        self.start()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        self.stop()

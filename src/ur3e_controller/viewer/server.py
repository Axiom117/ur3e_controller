from __future__ import annotations

import json
import threading
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import quote, unquote, urlparse

from mrex_contracts import ManipulatorState, ManipulatorStateFlags

from ..errors import ConfigurationError
from ..kinematics import DhParameters, UR3E_DH, forward_frames
from ..state.mirror import STATE_TOPIC, STATE_TOPIC_SIZE, STATE_WIRE_SIZE
from .model import ModelConfig, load_model
from .page import VIEWER_HTML

__all__ = [
    "StateHub",
    "ViewerHTTPServer",
    "ZmqStateSubscriber",
    "decode_state_message",
    "serve_viewer",
]


def decode_state_message(message: bytes) -> ManipulatorState:
    """Decode one 80-byte UR3e state message from the ZMQ mirror."""
    if len(message) != STATE_WIRE_SIZE:
        raise ValueError(f"state message must be exactly {STATE_WIRE_SIZE} bytes")
    topic = bytes(message[:STATE_TOPIC_SIZE]).rstrip(b"\0")
    if topic != STATE_TOPIC:
        raise ValueError(f"unexpected state topic {topic!r}")
    return ManipulatorState.from_bytes(message[STATE_TOPIC_SIZE:])


class StateHub:
    """Thread-safe latest-frame holder with condition notifications for SSE clients."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._frame: ManipulatorState | None = None
        self._version = 0
        self._closed = False

    def publish(self, frame: ManipulatorState) -> None:
        with self._condition:
            self._frame = frame
            self._version += 1
            self._condition.notify_all()

    def latest(self) -> tuple[int, ManipulatorState | None]:
        with self._condition:
            return self._version, self._frame

    def wait_for_update(self, after_version: int, timeout: float) -> tuple[int, ManipulatorState | None]:
        with self._condition:
            if self._version <= after_version and not self._closed:
                self._condition.wait(timeout)
            return self._version, self._frame

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()


class ZmqStateSubscriber:
    """Subscribe to the existing ur3e ZMQ state stream and feed a StateHub."""

    def __init__(self, endpoint: str, hub: StateHub, topic: bytes = STATE_TOPIC) -> None:
        import zmq

        self._zmq = zmq
        self._endpoint = endpoint
        self._hub = hub
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.SUB)
        self._socket.setsockopt(zmq.LINGER, 0)
        self._socket.setsockopt(zmq.CONFLATE, 1)
        self._socket.setsockopt(zmq.RCVTIMEO, 200)
        self._socket.connect(endpoint)
        self._socket.setsockopt(zmq.SUBSCRIBE, topic)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="ur3e-viewer-zmq", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                message = self._socket.recv()
            except self._zmq.Again:
                continue
            except Exception:
                break
            try:
                frame = decode_state_message(message)
            except ValueError:
                continue
            self._hub.publish(frame)

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        self._socket.close(linger=0)
        self._context.term()


def _state_payload(
    frame: ManipulatorState,
    dh: DhParameters = UR3E_DH,
) -> dict[str, object]:
    return {
        "seq": frame.seq,
        "timestamp_ns": frame.timestamp_ns,
        "device_id": frame.device_id,
        "joints_rad": list(frame.joint_positions),
        "frames": forward_frames(frame.joint_positions, dh=dh),
        "servo_enabled": bool(frame.state_flags & ManipulatorStateFlags.SERVO_ENABLED),
        "moving": bool(frame.state_flags & ManipulatorStateFlags.MOVING),
        "limit_or_estop": bool(frame.state_flags & ManipulatorStateFlags.LIMIT_OR_ESTOP),
    }


def _sse_frame(frame: ManipulatorState, dh: DhParameters = UR3E_DH) -> bytes:
    data = json.dumps(_state_payload(frame, dh), separators=(",", ":"))
    return f"data: {data}\n\n".encode("utf-8")


class _ViewerHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: object) -> None:
        return

    def _send_bytes(self, status: HTTPStatus, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        server: ViewerHTTPServer = self.server  # type: ignore[assignment]
        if path in ("/", "/index.html"):
            self._send_bytes(HTTPStatus.OK, "text/html; charset=utf-8", VIEWER_HTML.encode("utf-8"))
            return
        if path == "/state":
            _, frame = server.hub.latest()
            if frame is None:
                self._send_bytes(HTTPStatus.SERVICE_UNAVAILABLE, "application/json", b'{"detail":"no state yet"}\n')
                return
            body = json.dumps(_state_payload(frame, server.dh), separators=(",", ":")).encode("utf-8") + b"\n"
            self._send_bytes(HTTPStatus.OK, "application/json", body)
            return
        if path == "/events":
            self._stream_events(server)
            return
        if path == "/model/manifest.json":
            if server.model is None:
                self._send_bytes(HTTPStatus.NOT_FOUND, "application/json", b'{"detail":"no model configured"}\n')
                return
            payload = server.model.to_payload()
            links = payload["links"]
            assert isinstance(links, list)
            for link in links:
                assert isinstance(link, dict)
                link["url"] = "/model/files/" + quote(str(link["file"]))
            body = json.dumps(payload, separators=(",", ":")).encode("utf-8") + b"\n"
            self._send_bytes(HTTPStatus.OK, "application/json", body)
            return
        if path.startswith("/model/files/"):
            if server.model is None:
                self._send_bytes(HTTPStatus.NOT_FOUND, "text/plain; charset=utf-8", b"model not configured\n")
                return
            relative = unquote(path[len("/model/files/"):])
            try:
                model_path = server.model.resolve_file(relative)
                body = model_path.read_bytes()
            except (ConfigurationError, OSError):
                self._send_bytes(HTTPStatus.NOT_FOUND, "text/plain; charset=utf-8", b"model file not found\n")
                return
            self._send_bytes(HTTPStatus.OK, "application/octet-stream", body)
            return
        if path == "/favicon.ico":
            self._send_bytes(HTTPStatus.NO_CONTENT, "image/x-icon", b"")
            return
        self._send_bytes(HTTPStatus.NOT_FOUND, "text/plain; charset=utf-8", b"not found\n")

    def _stream_events(self, server: ViewerHTTPServer) -> None:
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        last_version = -1
        try:
            while not server.closing:
                version, frame = server.hub.wait_for_update(last_version, timeout=1.0)
                if frame is None:
                    self.wfile.write(b": waiting for state\n\n")
                    self.wfile.flush()
                    continue
                if version == last_version:
                    self.wfile.write(b": keepalive\n\n")
                else:
                    self.wfile.write(_sse_frame(frame, server.dh))
                    last_version = version
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


class ViewerHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        address: tuple[str, int],
        hub: StateHub,
        endpoint: str,
        model: ModelConfig | None = None,
        dh: DhParameters = UR3E_DH,
    ) -> None:
        self.hub = hub
        self.endpoint = endpoint
        self.model = model
        self.dh = dh
        self.closing = False
        super().__init__(address, _ViewerHandler)

    def shutdown(self) -> None:
        self.closing = True
        self.hub.close()
        super().shutdown()


def serve_viewer(
    endpoint: str = "tcp://127.0.0.1:5561",
    host: str = "127.0.0.1",
    port: int = 8080,
    model_dir: str | Path | None = None,
    dh: DhParameters = UR3E_DH,
) -> int:
    model = load_model(model_dir) if model_dir is not None else None
    hub = StateHub()
    server = ViewerHTTPServer((host, port), hub, endpoint, model=model, dh=dh)
    try:
        subscriber = ZmqStateSubscriber(endpoint, hub)
    except Exception:
        server.server_close()
        raise
    display_host = "127.0.0.1" if host in ("0.0.0.0", "::") else host
    model_note = f", model={model.name}" if model is not None else ""
    print(f"ur3e viewer: http://{display_host}:{server.server_address[1]}  (ZMQ {endpoint}{model_note})", flush=True)
    subscriber.start()
    try:
        server.serve_forever(poll_interval=0.2)
    finally:
        hub.close()
        subscriber.stop()
        server.server_close()
    return 0

from __future__ import annotations

import json
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import quote, unquote, urlparse

from mrex_contracts import ManipulatorState, ManipulatorStateFlags

from ..errors import ConfigurationError
from ..kinematics import DhParameters, TcpParameters, UR3E_DH, UR3E_TCP, forward_frames, forward_tcp_frame
from ..state.endpoints import connect_endpoint, preview_endpoint as derive_preview_endpoint
from ..state.mirror import STATE_TOPIC, STATE_TOPIC_SIZE, STATE_WIRE_SIZE
from .model import ModelConfig, load_model
from .page import render_viewer_html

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


PREVIEW_IDLE_TIMEOUT_S = 2.0


class StateHub:
    """Thread-safe latest-frame holder for live and dry-run preview streams."""

    def __init__(self, preview_timeout_s: float = PREVIEW_IDLE_TIMEOUT_S) -> None:
        self._condition = threading.Condition()
        self._live: ManipulatorState | None = None
        self._preview: ManipulatorState | None = None
        self._preview_updated_at = 0.0
        self._preview_timeout_s = preview_timeout_s
        self._version = 0
        self._closed = False

    def publish(self, frame: ManipulatorState, *, channel: str = "live") -> None:
        if channel not in ("live", "preview"):
            raise ValueError(f"unknown state channel {channel!r}")
        with self._condition:
            if channel == "live":
                self._live = frame
            else:
                self._preview = frame
                self._preview_updated_at = time.monotonic()
            self._version += 1
            self._condition.notify_all()

    def _preview_locked(self) -> ManipulatorState | None:
        if self._preview is None:
            return None
        if time.monotonic() - self._preview_updated_at > self._preview_timeout_s:
            return None
        return self._preview

    def latest(self, *, channel: str = "live") -> tuple[int, ManipulatorState | None]:
        with self._condition:
            frame = self._live if channel == "live" else self._preview_locked()
            return self._version, frame

    def wait_for_update(
        self, after_version: int, timeout: float
    ) -> tuple[int, ManipulatorState | None, ManipulatorState | None]:
        with self._condition:
            if self._version <= after_version and not self._closed:
                self._condition.wait(timeout)
            return self._version, self._live, self._preview_locked()

    def close(self) -> None:
        with self._condition:
            self._closed = True
            self._condition.notify_all()


class ZmqStateSubscriber:
    """Subscribe to a ur3e ZMQ state stream and feed a StateHub channel."""

    def __init__(
        self,
        endpoint: str,
        hub: StateHub,
        topic: bytes = STATE_TOPIC,
        *,
        channel: str = "live",
    ) -> None:
        import zmq

        self._zmq = zmq
        self._endpoint = endpoint
        self._hub = hub
        self._channel = channel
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
            self._hub.publish(frame, channel=self._channel)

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
    tcp: TcpParameters = UR3E_TCP,
) -> dict[str, object]:
    return {
        "seq": frame.seq,
        "timestamp_ns": frame.timestamp_ns,
        "device_id": frame.device_id,
        "joints_rad": list(frame.joint_positions),
        "frames": forward_frames(frame.joint_positions, dh=dh),
        "tcp": forward_tcp_frame(frame.joint_positions, dh=dh, tcp=tcp),
        "tcp_name": tcp.name,
        "servo_enabled": bool(frame.state_flags & ManipulatorStateFlags.SERVO_ENABLED),
        "moving": bool(frame.state_flags & ManipulatorStateFlags.MOVING),
        "limit_or_estop": bool(frame.state_flags & ManipulatorStateFlags.LIMIT_OR_ESTOP),
    }


def _sse_event(
    live: ManipulatorState | None,
    preview: ManipulatorState | None,
    dh: DhParameters = UR3E_DH,
    tcp: TcpParameters = UR3E_TCP,
) -> bytes:
    payload = {
        "live": _state_payload(live, dh, tcp) if live is not None else None,
        "preview": _state_payload(preview, dh, tcp) if preview is not None else None,
    }
    data = json.dumps(payload, separators=(",", ":"))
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
            try:
                html = render_viewer_html()
            except ConfigurationError as exc:
                self._send_bytes(
                    HTTPStatus.INTERNAL_SERVER_ERROR,
                    "text/plain; charset=utf-8",
                    f"viewer display config error: {exc}\n".encode("utf-8"),
                )
                return
            self._send_bytes(HTTPStatus.OK, "text/html; charset=utf-8", html.encode("utf-8"))
            return
        if path == "/state":
            _, frame = server.hub.latest()
            if frame is None:
                self._send_bytes(HTTPStatus.SERVICE_UNAVAILABLE, "application/json", b'{"detail":"no state yet"}\n')
                return
            body = json.dumps(_state_payload(frame, server.dh, server.tcp), separators=(",", ":")).encode("utf-8") + b"\n"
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
        last_version = 0
        last_preview_active = False
        try:
            while not server.closing:
                version, live, preview = server.hub.wait_for_update(last_version, timeout=1.0)
                preview_active = preview is not None
                if live is None and preview is None and not last_preview_active:
                    self.wfile.write(b": waiting for state\n\n")
                    self.wfile.flush()
                    continue
                if version == last_version and preview_active == last_preview_active:
                    self.wfile.write(b": keepalive\n\n")
                else:
                    self.wfile.write(_sse_event(live, preview, server.dh, server.tcp))
                    last_version = version
                    last_preview_active = preview_active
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
        tcp: TcpParameters = UR3E_TCP,
    ) -> None:
        self.hub = hub
        self.endpoint = endpoint
        self.model = model
        self.dh = dh
        self.tcp = tcp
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
    tcp: TcpParameters = UR3E_TCP,
    preview_endpoint: str | None = None,
) -> int:
    render_viewer_html()
    model = load_model(model_dir) if model_dir is not None else None
    hub = StateHub()
    live_endpoint = connect_endpoint(endpoint)
    preview_connect = (
        connect_endpoint(preview_endpoint)
        if preview_endpoint is not None
        else derive_preview_endpoint(live_endpoint)
    )
    server = ViewerHTTPServer((host, port), hub, live_endpoint, model=model, dh=dh, tcp=tcp)
    try:
        subscriber = ZmqStateSubscriber(live_endpoint, hub, channel="live")
        preview_subscriber = ZmqStateSubscriber(preview_connect, hub, channel="preview")
    except Exception:
        server.server_close()
        raise
    display_host = "127.0.0.1" if host in ("0.0.0.0", "::") else host
    model_note = f", model={model.name}" if model is not None else ""
    print(
        f"ur3e viewer: http://{display_host}:{server.server_address[1]}  "
        f"(ZMQ {live_endpoint}, preview {preview_connect}{model_note})",
        flush=True,
    )
    subscriber.start()
    preview_subscriber.start()
    try:
        server.serve_forever(poll_interval=0.2)
    finally:
        hub.close()
        subscriber.stop()
        preview_subscriber.stop()
        server.server_close()
    return 0

import json
import threading
import time
import urllib.error
import urllib.request
from dataclasses import replace

import pytest
import zmq
from mrex_contracts import ManipulatorState, ManipulatorStateFlags

from ur3e_controller.errors import ConfigurationError
from ur3e_controller.kinematics import UR3E_DH, forward_frames
from ur3e_controller.state.mirror import STATE_TOPIC, STATE_TOPIC_SIZE, STATE_WIRE_SIZE
from ur3e_controller.viewer import (
    StateHub,
    ViewerHTTPServer,
    ZmqStateSubscriber,
    decode_state_message,
    load_model,
)


def _frame(seq: int = 7) -> ManipulatorState:
    return ManipulatorState(
        timestamp_ns=123,
        joint_positions=(0.1, 0.2, 0.3, 0.4, 0.5, 0.6),
        seq=seq,
        device_id=2,
        state_flags=int(ManipulatorStateFlags.SERVO_ENABLED | ManipulatorStateFlags.MOVING),
    )


def _wire(frame: ManipulatorState) -> bytes:
    return STATE_TOPIC.ljust(STATE_TOPIC_SIZE, b"\0") + frame.to_bytes()


def test_decode_state_message_checks_wire_format() -> None:
    frame = _frame()
    message = _wire(frame)
    assert len(message) == STATE_WIRE_SIZE == 80
    assert decode_state_message(message) == frame
    with pytest.raises(ValueError, match="80 bytes"):
        decode_state_message(message[:-1])
    wrong_topic = b"manipulator/other"[:STATE_TOPIC_SIZE].ljust(STATE_TOPIC_SIZE, b"\0")
    with pytest.raises(ValueError, match="topic"):
        decode_state_message(wrong_topic + frame.to_bytes())


def test_viewer_server_serves_html_state_and_sse() -> None:
    hub = StateHub()
    server = ViewerHTTPServer(("127.0.0.1", 0), hub, "tcp://127.0.0.1:5561")
    thread = threading.Thread(
        target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True
    )
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with urllib.request.urlopen(base + "/", timeout=2) as response:
            html = response.read().decode("utf-8")
        assert "UR3e VIEWER" in html
        assert "dhTransform" not in html and "const DH" not in html
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(base + "/state", timeout=2)
        assert error.value.code == 503

        hub.publish(_frame())
        with urllib.request.urlopen(base + "/state", timeout=2) as response:
            payload = json.loads(response.read())
        assert payload["seq"] == 7
        assert payload["joints_rad"] == [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
        assert len(payload["frames"]) == 7
        assert payload["servo_enabled"] and payload["moving"]

        with urllib.request.urlopen(base + "/events", timeout=3) as response:
            line = response.readline().decode("utf-8")
        assert line.startswith("data: ")
        assert json.loads(line[6:])["seq"] == 7
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def _write_model_files(tmp_path) -> None:
    (tmp_path / "base.stl").write_bytes(b"binary-stl-fixture")
    (tmp_path / "manifest.yaml").write_text(
        "name: Test UR3e\n"
        "scale: 0.001\n"
        "links:\n"
        "  - name: base\n"
        "    file: base.stl\n"
        "    frame: 0\n"
        "    translation_m: [0.0, 0.0, 0.0]\n"
        "    rotation_rpy_deg: [0.0, 0.0, 0.0]\n"
        "    color: '#6e7681'\n",
        encoding="utf-8",
    )


def test_load_model_validates_manifest_and_paths(tmp_path) -> None:
    _write_model_files(tmp_path)
    model = load_model(tmp_path)
    assert model.name == "Test UR3e"
    assert model.scale == 0.001
    assert model.links[0].frame == 0
    payload = model.to_payload()
    payload_links = payload["links"]
    assert isinstance(payload_links, list) and payload_links
    assert isinstance(payload_links[0], dict)
    assert payload_links[0]["file"] == "base.stl"
    assert model.resolve_file("base.stl").name == "base.stl"
    with pytest.raises(ConfigurationError, match="escapes"):
        model.resolve_file("../outside.stl")

    bad_dir = tmp_path / "bad"
    bad_dir.mkdir()
    (bad_dir / "manifest.yaml").write_text(
        "links:\n  - file: missing.stl\n    frame: 0\n",
        encoding="utf-8",
    )
    with pytest.raises(ConfigurationError, match="not found"):
        load_model(bad_dir)


def test_viewer_server_serves_model_manifest_and_mesh(tmp_path) -> None:
    _write_model_files(tmp_path)
    model = load_model(tmp_path)
    hub = StateHub()
    server = ViewerHTTPServer(("127.0.0.1", 0), hub, "tcp://127.0.0.1:5561", model=model)
    thread = threading.Thread(
        target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True
    )
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with urllib.request.urlopen(base + "/model/manifest.json", timeout=2) as response:
            payload = json.loads(response.read())
        assert payload["name"] == "Test UR3e"
        links = payload["links"]
        assert isinstance(links, list) and links
        first = links[0]
        assert isinstance(first, dict)
        assert first["url"] == "/model/files/base.stl"
        with urllib.request.urlopen(base + str(first["url"]), timeout=2) as response:
            assert response.read() == b"binary-stl-fixture"
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(base + "/model/files/..%2Foutside.stl", timeout=2)
        assert error.value.code == 404
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_viewer_server_without_model_returns_404() -> None:
    hub = StateHub()
    server = ViewerHTTPServer(("127.0.0.1", 0), hub, "tcp://127.0.0.1:5561")
    thread = threading.Thread(
        target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True
    )
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(base + "/model/manifest.json", timeout=2)
        assert error.value.code == 404
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_zmq_subscriber_forwards_latest_state_frame() -> None:
    context = zmq.Context()
    publisher = context.socket(zmq.PUB)
    port = publisher.bind_to_random_port("tcp://127.0.0.1")
    hub = StateHub()
    subscriber = ZmqStateSubscriber(f"tcp://127.0.0.1:{port}", hub)
    subscriber.start()
    try:
        for _ in range(100):
            publisher.send(_wire(_frame(seq=9)))
            _, frame = hub.latest()
            if frame is not None:
                break
            time.sleep(0.02)
        else:
            raise AssertionError("subscriber did not receive a state frame")
        assert frame.seq == 9
        assert frame.joint_positions == (0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
    finally:
        subscriber.stop()
        publisher.close(linger=0)
        context.term()


def test_viewer_payload_frames_use_configured_kinematics() -> None:
    dh = replace(UR3E_DH, d=(0.16, 0.0, 0.0, 0.13105, 0.08535, 0.0921))
    hub = StateHub()
    server = ViewerHTTPServer(("127.0.0.1", 0), hub, "tcp://127.0.0.1:5561", dh=dh)
    thread = threading.Thread(
        target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True
    )
    thread.start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        frame = _frame()
        hub.publish(frame)
        with urllib.request.urlopen(base + "/state", timeout=2) as response:
            payload = json.loads(response.read())
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)
    expected = [
        [list(row) for row in matrix]
        for matrix in forward_frames(frame.joint_positions, dh=dh)
    ]
    assert payload["frames"] == expected

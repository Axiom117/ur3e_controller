import threading
from pathlib import Path

import pytest
import zmq
from mrex_contracts import ManipulatorState, ManipulatorStateFlags
from mrex_contracts.frames import DeviceId

from ur3e_controller import cli
from ur3e_controller.cli import main
from ur3e_controller.config import Config
from ur3e_controller.state import LatestFramePublisher, STATE_TOPIC, preview_endpoint
from ur3e_controller.viewer import decode_state_message


ROOT = Path(__file__).parents[1]


def test_validate_script_opens_no_connection(capsys) -> None:
    assert main(["validate-script", str(ROOT / "scripts" / "dry_run.example.yaml")]) == 0
    assert "no robot connection opened" in capsys.readouterr().out


def test_mock_cli_executes_example() -> None:
    assert main(["--config", str(ROOT / "configs" / "ur3e.example.yaml"),
                 "run-script", str(ROOT / "scripts" / "dry_run.example.yaml")]) == 0


def test_dry_run_syncs_live_pose_and_publishes_preview(tmp_path, capsys) -> None:
    live_endpoint = "tcp://127.0.0.1:5571"
    preview = preview_endpoint(live_endpoint)
    live_joints = (0.4, -0.3, 0.2, -0.1, 0.5, -0.2)
    script_path = tmp_path / "sync.yaml"
    script_path.write_text(
        "steps:\n"
        "  - action: set_servo\n    enabled: true\n"
        "  - action: move_joints\n"
        f"    target: {list(live_joints)}\n"
        "    speed: 0.5\n    acceleration: 1.0\n    dwell_s: 0.8\n",
        encoding="utf-8",
    )
    config_path = tmp_path / "dry_run.yaml"
    config_path.write_text(
        f'backend: mock\nstate_publish_endpoint: "{live_endpoint}"\n'
        "state_rate_hz: 100\nmock_realtime: false\n",
        encoding="utf-8",
    )

    live_frame = ManipulatorState(
        timestamp_ns=1,
        joint_positions=live_joints,
        seq=5,
        device_id=DeviceId.UR3E,
        state_flags=int(ManipulatorStateFlags.SERVO_ENABLED),
    )
    publisher = LatestFramePublisher(live_endpoint)
    stop_live = threading.Event()

    def publish_live() -> None:
        while not stop_live.is_set():
            publisher.publish(live_frame)
            stop_live.wait(0.01)

    live_thread = threading.Thread(target=publish_live, daemon=True)
    live_thread.start()

    context = zmq.Context()
    socket = context.socket(zmq.SUB)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.RCVTIMEO, 200)
    socket.setsockopt(zmq.CONFLATE, 1)
    socket.connect(preview)
    socket.setsockopt(zmq.SUBSCRIBE, STATE_TOPIC)
    received: list[ManipulatorState] = []
    stop_subscriber = threading.Event()

    def read_preview() -> None:
        while not stop_subscriber.is_set():
            try:
                message = socket.recv()
            except zmq.Again:
                continue
            except Exception:
                return
            try:
                received.append(decode_state_message(message))
            except ValueError:
                continue
            return

    subscriber_thread = threading.Thread(target=read_preview, daemon=True)
    subscriber_thread.start()
    try:
        assert main([
            "--config", str(config_path),
            "run-script", str(script_path),
            "--dry-run",
        ]) == 0
        subscriber_thread.join(timeout=2.0)
        assert received, "dry-run did not publish preview state"
        assert received[0].joint_positions == pytest.approx(live_joints)
    finally:
        stop_live.set()
        stop_subscriber.set()
        subscriber_thread.join(timeout=1.0)
        live_thread.join(timeout=1.0)
        socket.close(linger=0)
        context.term()
        publisher.close()
    assert "synced initial pose" in capsys.readouterr().out


def test_dry_run_forces_realtime_mock_motion(monkeypatch, tmp_path) -> None:
    captured: dict[str, Config] = {}

    class FakeController:
        uses_external_state_publisher = False

        def __init__(self, config: Config, **kwargs: object) -> None:
            captured["config"] = config

        def __enter__(self) -> "FakeController":
            return self

        def __exit__(self, *args: object) -> None:
            return None

        def run_script(self, script: object, *, on_step: object = None) -> None:
            return None

    monkeypatch.setattr(cli, "Ur3eController", FakeController)
    config_path = tmp_path / "dry_run.yaml"
    config_path.write_text("backend: rtde\nmock_realtime: false\n", encoding="utf-8")
    assert main([
        "--config", str(config_path),
        "run-script", str(ROOT / "scripts" / "dry_run.example.yaml"),
        "--dry-run",
    ]) == 0
    assert captured["config"].backend == "mock"
    assert captured["config"].mock_realtime is True


def test_validate_session_opens_no_connection(capsys) -> None:
    assert main(["validate-session", str(ROOT / "scripts" / "session.example.yaml")]) == 0
    assert "2 commands; no robot connection opened" in capsys.readouterr().out


def test_session_runs_operator_commands_with_mock(monkeypatch, capsys) -> None:
    replies = iter(["status", "to_glass", "status", "bogus", "quit"])
    monkeypatch.setattr("builtins.input", lambda prompt="": next(replies))
    assert main(["session", str(ROOT / "scripts" / "session.example.yaml")]) == 0
    output = capsys.readouterr().out
    assert "to_glass completed" in output
    assert "tcp_mm=[100.000, -150.000, 300.000" in output
    assert "unknown command 'bogus'" in output


def test_session_requires_yes_for_rtde(monkeypatch, tmp_path, capsys) -> None:
    config_path = tmp_path / "rtde.yaml"
    config_path.write_text("backend: rtde\n", encoding="utf-8")
    monkeypatch.setattr("builtins.input", lambda prompt="": "quit")
    assert main([
        "--config", str(config_path),
        "session", str(ROOT / "scripts" / "session.example.yaml"),
    ]) == 2
    assert "refusing real motion without --yes" in capsys.readouterr().err


def test_session_dry_run_forces_mock_and_skips_yes(monkeypatch, tmp_path) -> None:
    config_path = tmp_path / "rtde.yaml"
    config_path.write_text("backend: rtde\nmock_realtime: false\n", encoding="utf-8")
    monkeypatch.setattr("builtins.input", lambda prompt="": "quit")
    assert main([
        "--config", str(config_path),
        "session", str(ROOT / "scripts" / "session.example.yaml"),
        "--dry-run",
    ]) == 0

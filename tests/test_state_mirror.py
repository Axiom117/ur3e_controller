import time

import zmq
from mrex_contracts import ManipulatorState, ManipulatorStateFlags
from mrex_contracts.frames import DeviceId

from ur3e_controller.config import Config
from ur3e_controller.core.controller import Ur3eController
from ur3e_controller.core.script import MotionScript, ServoStep
from ur3e_controller.state import StateMonitor, connect_endpoint, preview_endpoint
from ur3e_controller.state.mirror import STATE_TOPIC, STATE_TOPIC_SIZE, STATE_WIRE_SIZE

def test_state_mirror_delivers_exact_64_byte_latest_frames() -> None:
    context = zmq.Context()
    socket = context.socket(zmq.SUB)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.RCVTIMEO, 4000)
    socket.setsockopt(zmq.CONFLATE, 1)
    socket.connect("tcp://127.0.0.1:5561")
    socket.setsockopt(zmq.SUBSCRIBE, STATE_TOPIC)
    config = Config(state_publish_endpoint="tcp://127.0.0.1:5561", state_rate_hz=100)
    try:
        with Ur3eController(config) as controller:
            controller.set_servo_enabled(True)
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                message = socket.recv()
                topic = message[:STATE_TOPIC_SIZE].rstrip(b"\0")
                payload = message[STATE_TOPIC_SIZE:]
                frame = ManipulatorState.from_bytes(payload)
                if frame.state_flags & ManipulatorStateFlags.SERVO_ENABLED:
                    break
            else:
                raise AssertionError("no servo-enabled state was mirrored; first frame may precede subscription")
        assert topic == STATE_TOPIC
        assert len(message) == STATE_WIRE_SIZE == 80
        assert len(payload) == 64
        assert frame.device_id == DeviceId.UR3E
        assert frame.seq > 0
        assert frame.joint_positions == (0.0,) * 6
        assert ManipulatorState.from_bytes(frame.to_bytes()) == frame
    finally:
        socket.close()
        context.term()


def test_state_monitor_publishes_continuously_until_stopped() -> None:
    context = zmq.Context()
    socket = context.socket(zmq.SUB)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.RCVTIMEO, 4000)
    socket.setsockopt(zmq.CONFLATE, 1)
    socket.connect("tcp://127.0.0.1:5562")
    socket.setsockopt(zmq.SUBSCRIBE, STATE_TOPIC)
    config = Config(state_publish_endpoint="tcp://127.0.0.1:5562", state_rate_hz=100)
    try:
        with StateMonitor(config):
            first = ManipulatorState.from_bytes(socket.recv()[STATE_TOPIC_SIZE:])
            second = ManipulatorState.from_bytes(socket.recv()[STATE_TOPIC_SIZE:])
        assert first.device_id == DeviceId.UR3E
        assert second.seq > first.seq
    finally:
        socket.close()
        context.term()


def test_preview_endpoint_uses_next_port_and_loopback_connection() -> None:
    assert preview_endpoint("tcp://0.0.0.0:5561") == "tcp://0.0.0.0:5562"
    assert connect_endpoint("tcp://0.0.0.0:5561") == "tcp://127.0.0.1:5561"
    assert connect_endpoint("tcp://[::]:5562") == "tcp://[::1]:5562"


def test_controller_reuses_existing_state_publisher() -> None:
    config = Config(state_publish_endpoint="tcp://127.0.0.1:5563", state_rate_hz=100)
    with StateMonitor(config):
        with Ur3eController(config) as controller:
            assert controller.uses_external_state_publisher
            controller.run_script(MotionScript((ServoStep(True),)))

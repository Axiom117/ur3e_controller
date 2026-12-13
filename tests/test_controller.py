import pytest

from ur3e_controller.config import Config
from ur3e_controller.controller import Ur3eController
from ur3e_controller.errors import HardwareError
from ur3e_controller.script import JointStep, MotionScript, ServoStep


def test_stop_is_idempotent_after_failed_start() -> None:
    controller = Ur3eController(Config())
    controller.stop()
    controller.stop()


def test_motion_requires_explicit_enable() -> None:
    with Ur3eController(Config()) as controller:
        with pytest.raises(HardwareError, match="enable the servos"):
            controller.run_script(MotionScript((JointStep((0.0,) * 6, 0.1, 0.2),)))


def test_requested_stop_prevents_subsequent_steps() -> None:
    with Ur3eController(Config()) as controller:
        controller.run_script(MotionScript((ServoStep(True),)))
        controller.request_stop()
        with pytest.raises(HardwareError, match="stop requested"):
            controller.run_script(MotionScript((JointStep((0.0,) * 6, 0.1, 0.2),)))


def test_no_kernel_or_superproject_import_is_required() -> None:
    import ur3e_controller
    assert "kernel" not in ur3e_controller.__dict__

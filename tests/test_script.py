from dataclasses import replace
from pathlib import Path

import pytest

from ur3e_controller.config import Config, load_config
from ur3e_controller.core.controller import Ur3eController
from ur3e_controller.errors import ConfigurationError, SafetyError
from ur3e_controller.core.script import JointStep, MotionScript, TcpStep, load_script
from ur3e_controller.core.validation import validate_script
from ur3e_controller.kinematics import UR3E_DH


EXAMPLE = Path(__file__).parents[1] / "scripts" / "dry_run.example.yaml"


def test_example_script_runs_without_hardware() -> None:
    script = load_script(EXAMPLE)
    config = replace(Config(), state_publish_endpoint=None)
    validate_script(script, config)
    with Ur3eController(config) as controller:
        controller.run_script(script)
        assert controller.snapshot().joints_rad[1] == -1.4
        assert not controller.snapshot().servo_enabled


def test_every_motion_is_validated_before_the_first_backend_call() -> None:
    config = Config()
    script = load_script(EXAMPLE)
    bad = replace(script, steps=script.steps + (JointStep((99.0,) * 6, 0.1, 0.2),))
    with pytest.raises(SafetyError, match="step 5.*joint 1"):
        validate_script(bad, config)


def test_cartesian_speed_and_envelope_are_enforced() -> None:
    config = Config()
    target = (0.0, 0.0, 300.0, 0.0, 0.0, 0.0)
    with pytest.raises(SafetyError, match="TCP speed"):
        validate_script(MotionScript((TcpStep(target, 101.0, 100.0),)), config)
    with pytest.raises(SafetyError, match="Cartesian axis 2"):
        validate_script(MotionScript((TcpStep((0, 0, -100, 0, 0, 0), 10.0, 100.0),)), config)


def test_unknown_script_fields_are_rejected(tmp_path: Path) -> None:
    path = tmp_path / "bad.yaml"
    path.write_text("steps:\n  - action: move_joints\n    target: [0, 0, 0, 0, 0, 0]\n    typo: 1\n")
    with pytest.raises(ConfigurationError, match="allowed fields"):
        load_script(path)


def test_default_configuration_does_not_open_a_publisher() -> None:
    assert load_config().state_publish_endpoint is None


def test_config_loads_dh_parameters_and_rejects_invalid_structure(tmp_path: Path) -> None:
    path = tmp_path / "config.yaml"
    path.write_text(
        "dh:\n"
        "  a: [0.0, -0.25, -0.21, 0.0, 0.0, 0.0]\n"
        "  d: [0.16, 0.0, 0.0, 0.13, 0.09, 0.1]\n"
        "  alpha: [1.5707963267948966, 0.0, 0.0, 1.5707963267948966, -1.5707963267948966, 0.0]\n",
        encoding="utf-8",
    )
    config = load_config(path)
    assert config.dh.a == (0.0, -0.25, -0.21, 0.0, 0.0, 0.0)
    assert config.dh.d == (0.16, 0.0, 0.0, 0.13, 0.09, 0.1)
    assert config.dh.alpha == UR3E_DH.alpha

    bad = tmp_path / "bad.yaml"
    bad.write_text("dh:\n  alpha: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]\n", encoding="utf-8")
    with pytest.raises(ConfigurationError, match="alpha"):
        load_config(bad)

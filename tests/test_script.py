import math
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


def test_config_loads_tcp_definition_and_rejects_invalid_values(tmp_path: Path) -> None:
    path = tmp_path / "tcp.yaml"
    path.write_text(
        "tcp:\n"
        "  name: Tool_flange\n"
        "  offset_mm: [10.0, 20.0, 30.0]\n"
        "  rotation_deg: [0.0, 0.0, 90.0]\n",
        encoding="utf-8",
    )
    tcp = load_config(path).tcp
    assert tcp.name == "Tool_flange"
    assert tcp.offset_mm == (10.0, 20.0, 30.0)
    assert tcp.rotation_deg == (0.0, 0.0, 90.0)

    bad = tmp_path / "bad_tcp.yaml"
    bad.write_text("tcp:\n  offset_mm: [1.0, 2.0]\n", encoding="utf-8")
    with pytest.raises(ConfigurationError, match="tcp.offset_mm"):
        load_config(bad)


def test_move_joints_accepts_degrees(tmp_path: Path) -> None:
    path = tmp_path / "deg.yaml"
    path.write_text(
        "steps:\n"
        "  - action: set_servo\n    enabled: true\n"
        "  - action: move_joints\n"
        "    target_deg: [0, -90, 0, -90, 0, 0]\n"
        "    speed: 0.5\n"
        "    acceleration: 1.0\n",
        encoding="utf-8",
    )
    script = load_script(path)
    step = script.steps[1]
    assert isinstance(step, JointStep)
    assert step.target == pytest.approx(
        (0.0, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0), abs=1e-12
    )
    with Ur3eController(replace(Config(), state_publish_endpoint=None)) as controller:
        controller.run_script(script)
        assert controller.snapshot().joints_rad[1] == pytest.approx(-math.pi / 2, abs=1e-9)


def test_move_joints_rejects_both_or_neither_target_unit(tmp_path: Path) -> None:
    both = tmp_path / "both.yaml"
    both.write_text(
        "steps:\n"
        "  - action: move_joints\n"
        "    target: [0, 0, 0, 0, 0, 0]\n"
        "    target_deg: [0, 0, 0, 0, 0, 0]\n",
        encoding="utf-8",
    )
    with pytest.raises(ConfigurationError, match="exactly one of target"):
        load_script(both)

    neither = tmp_path / "neither.yaml"
    neither.write_text("steps:\n  - action: move_joints\n    speed: 0.5\n", encoding="utf-8")
    with pytest.raises(ConfigurationError, match="exactly one of target"):
        load_script(neither)


def test_session_loads_named_waypoints_and_commands(tmp_path: Path) -> None:
    from ur3e_controller.core.session import command_script, load_session, validate_session

    path = tmp_path / "session.yaml"
    path.write_text(
        "waypoints:\n"
        "  mesh:\n"
        "    target: [100.0, -200.0, 300.0, 0.0, 0.0, 0.0]\n"
        "    speed: 10.0\n"
        "    acceleration: 50.0\n"
        "  mesh_high:\n"
        "    target: [100.0, -200.0, 360.0, 0.0, 0.0, 0.0]\n"
        "commands:\n"
        "  lift: [mesh, mesh_high]\n",
        encoding="utf-8",
    )
    procedure = load_session(path)
    assert list(procedure.commands) == ["lift"]
    assert procedure.commands["lift"] == ("mesh", "mesh_high")
    assert procedure.waypoints["mesh"].speed_mm_s == 10.0
    assert procedure.waypoints["mesh_high"].speed_mm_s == 20.0
    validate_session(procedure, Config())
    steps = command_script(procedure, "lift").steps
    assert all(isinstance(step, TcpStep) for step in steps)
    assert [step.target for step in steps if isinstance(step, TcpStep)] == [
        (100.0, -200.0, 300.0, 0.0, 0.0, 0.0),
        (100.0, -200.0, 360.0, 0.0, 0.0, 0.0),
    ]


def test_session_rejects_unknown_waypoint_and_reserved_command(tmp_path: Path) -> None:
    from ur3e_controller.core.session import load_session

    unknown = tmp_path / "unknown.yaml"
    unknown.write_text(
        "waypoints:\n"
        "  mesh:\n"
        "    target: [100.0, -200.0, 300.0, 0.0, 0.0, 0.0]\n"
        "commands:\n"
        "  go: [mesh, missing]\n",
        encoding="utf-8",
    )
    with pytest.raises(ConfigurationError, match="unknown waypoint 'missing'"):
        load_session(unknown)

    reserved = tmp_path / "reserved.yaml"
    reserved.write_text(
        "waypoints:\n"
        "  mesh:\n"
        "    target: [100.0, -200.0, 300.0, 0.0, 0.0, 0.0]\n"
        "commands:\n"
        "  status: [mesh]\n",
        encoding="utf-8",
    )
    with pytest.raises(ConfigurationError, match="reserved"):
        load_session(reserved)


def test_session_validates_waypoints_before_connecting(tmp_path: Path) -> None:
    from ur3e_controller.core.session import load_session, validate_session

    path = tmp_path / "out_of_envelope.yaml"
    path.write_text(
        "waypoints:\n"
        "  mesh:\n"
        "    target: [100.0, -200.0, -10.0, 0.0, 0.0, 0.0]\n"
        "commands:\n"
        "  go: [mesh]\n",
        encoding="utf-8",
    )
    with pytest.raises(SafetyError, match="waypoint 'mesh'.*Cartesian axis 2"):
        validate_session(load_session(path), Config())

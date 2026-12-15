from __future__ import annotations

from ..config import Config
from ..errors import ConfigurationError, SafetyError
from .safety import SafetyGate
from .script import JointStep, MotionScript, ServoStep, TcpStep


def validate_script(script: MotionScript, config: Config) -> None:
    """Validate the entire program before connecting to a real robot."""
    gate = SafetyGate(config.limits)
    for index, step in enumerate(script.steps, 1):
        try:
            if isinstance(step, JointStep):
                gate.joints(step.target)
                gate.joint_motion(step.speed_rad_s, step.acceleration_rad_s2)
            elif isinstance(step, TcpStep):
                gate.pose(step.target)
                gate.tcp_motion(step.speed_mm_s, step.acceleration_mm_s2)
            elif not isinstance(step, ServoStep):
                raise ConfigurationError(f"unsupported step type: {type(step).__name__}")
        except SafetyError as exc:
            raise SafetyError(f"step {index}: {exc}") from exc

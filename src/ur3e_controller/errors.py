class Ur3eError(RuntimeError):
    """Base error for controller, configuration and safety failures."""


class ConfigurationError(Ur3eError):
    """Configuration or a motion script is invalid."""


class SafetyError(Ur3eError):
    """A command violates a configured motion boundary."""


class HardwareError(Ur3eError):
    """The robot backend cannot complete a command."""

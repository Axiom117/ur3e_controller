from __future__ import annotations

from urllib.parse import urlsplit

from ..errors import ConfigurationError


def _tcp_host_port(endpoint: str) -> tuple[str, int]:
    parts = urlsplit(endpoint)
    if parts.scheme != "tcp" or not parts.hostname or parts.port is None:
        raise ConfigurationError(f"state endpoint must be a tcp://host:port endpoint: {endpoint!r}")
    return parts.hostname, parts.port


def _format_endpoint(host: str, port: int) -> str:
    if ":" in host:
        host = f"[{host}]"
    return f"tcp://{host}:{port}"


def preview_endpoint(endpoint: str) -> str:
    """Return the dry-run preview endpoint paired with a primary endpoint."""
    host, port = _tcp_host_port(endpoint)
    if port >= 65535:
        raise ConfigurationError(f"cannot allocate a preview endpoint after port {port}")
    return _format_endpoint(host, port + 1)


def connect_endpoint(endpoint: str) -> str:
    """Normalize wildcard bind addresses to a loopback address for ZMQ clients."""
    host, port = _tcp_host_port(endpoint)
    if host in ("*", "0.0.0.0"):
        host = "127.0.0.1"
    elif host == "::":
        host = "::1"
    return _format_endpoint(host, port)

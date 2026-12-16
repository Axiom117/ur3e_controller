from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from dataclasses import asdict, replace

from .backends.base import BackendFactory, RobotBackend
from .backends.mock import create_backend
from .config import Config, load_config
from .core.controller import Ur3eController
from .errors import Ur3eError
from .core.script import load_script
from .core.validation import validate_script
from .state import connect_endpoint, preview_endpoint, read_latest_state
from .units import Joints, joints


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="ur3e", description="Standalone UR3e motion-script runner")
    parser.add_argument("--config", help="YAML configuration; defaults to a safe offline mock")
    subparsers = parser.add_subparsers(dest="command", required=True)
    run = subparsers.add_parser("run-script", help="validate, then execute a motion script")
    run.add_argument("script")
    run.add_argument("--dry-run", action="store_true",
                     help="force the in-memory mock backend with real-time motion, "
                          "synced from any live monitor state")
    run.add_argument("--yes", action="store_true", help="required confirmation for backend=rtde")
    run.add_argument("--no-publish", action="store_true",
                     help="do not start a local state publisher (e.g. when ur3e monitor is running)")
    validate = subparsers.add_parser("validate-script", help="validate a script without opening a connection")
    validate.add_argument("script")
    subparsers.add_parser("show-config", help="print the resolved configuration")
    subparsers.add_parser("monitor", help="continuously publish robot state without sending motion")
    view = subparsers.add_parser("view", help="serve a browser 3D viewer for the ZMQ state stream")
    view.add_argument("--endpoint", default="tcp://127.0.0.1:5561",
                      help="ZMQ state publisher endpoint to subscribe to")
    view.add_argument("--preview-endpoint",
                      help="ZMQ dry-run preview endpoint (default: primary endpoint port + 1)")
    view.add_argument("--http-host", default="127.0.0.1", help="HTTP bind host for the viewer")
    view.add_argument("--http-port", type=int, default=8080, help="HTTP bind port for the viewer")
    view.add_argument("--model-dir", help="directory with manifest.yaml and per-link STL meshes")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = _parser().parse_args(argv)
    try:
        config = load_config(args.config)
        if args.command == "show-config":
            print(json.dumps(asdict(config), indent=2))
            return 0
        if args.command == "view":
            from .viewer import serve_viewer
            return serve_viewer(
                endpoint=args.endpoint,
                preview_endpoint=args.preview_endpoint,
                host=args.http_host,
                port=args.http_port,
                model_dir=args.model_dir,
                dh=config.dh,
                tcp=config.tcp,
            )
        if args.command == "monitor":
            from .state.monitor import StateMonitor
            if not config.state_publish_endpoint:
                raise Ur3eError("monitor requires state_publish_endpoint in the configuration")
            with StateMonitor(config) as monitor:
                print(
                    f"ur3e monitor: connected to {config.host}; publishing state on "
                    f"{config.state_publish_endpoint} at {config.state_rate_hz:g} Hz (Ctrl+C to stop)",
                    flush=True,
                )
                try:
                    monitor.wait()
                except KeyboardInterrupt:
                    pass
            print("monitor stopped")
            return 0
        script = load_script(args.script)
        if args.command == "run-script" and args.no_publish:
            config = replace(config, state_publish_endpoint=None)
        dry_run_initial_joints: Joints | None = None
        backend_factory: BackendFactory | None = None
        if args.command == "run-script" and args.dry_run:
            if config.state_publish_endpoint:
                live_endpoint = connect_endpoint(config.state_publish_endpoint)
                live_state = read_latest_state(live_endpoint)
                if live_state is not None:
                    dry_run_initial_joints = joints(live_state.joint_positions)
                    print(
                        f"dry run: synced initial pose from {live_endpoint}",
                        flush=True,
                    )
                else:
                    print(
                        f"dry run: no live state on {live_endpoint}; starting from zero pose",
                        flush=True,
                    )
                config = replace(
                    config,
                    backend="mock",
                    mock_realtime=True,
                    state_publish_endpoint=preview_endpoint(config.state_publish_endpoint),
                )
            else:
                config = replace(config, backend="mock", mock_realtime=True)
            if dry_run_initial_joints is not None:
                initial_joints = dry_run_initial_joints

                def dry_run_backend_factory(config: Config) -> RobotBackend:
                    return create_backend(config, initial_joints=initial_joints)

                backend_factory = dry_run_backend_factory
        validate_script(script, config)
        if args.command == "validate-script":
            print(f"validated {len(script.steps)} steps; no robot connection opened")
            return 0
        if config.backend == "rtde" and not args.yes:
            raise Ur3eError("refusing real motion without --yes; review limits and clear the workspace")
        with Ur3eController(
            config,
            backend_factory=backend_factory,
            allow_external_state_publisher=not args.dry_run,
        ) as controller:
            if controller.uses_external_state_publisher:
                print(
                    f"state endpoint {config.state_publish_endpoint} is already in use; "
                    "using the external state publisher",
                    flush=True,
                )
            controller.run_script(
                script,
                on_step=lambda index, step: print(f"step {index}: {type(step).__name__}", flush=True),
            )
        print("script completed")
        return 0
    except KeyboardInterrupt:
        print("interrupted; controller cleanup requested", file=sys.stderr)
        return 130
    except Ur3eError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

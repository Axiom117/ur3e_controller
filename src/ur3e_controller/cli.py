from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Sequence
from dataclasses import asdict

from .config import load_config
from .core.controller import Ur3eController
from .errors import Ur3eError
from .core.script import load_script
from .core.validation import validate_script


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="ur3e", description="Standalone UR3e motion-script runner")
    parser.add_argument("--config", help="YAML configuration; defaults to a safe offline mock")
    subparsers = parser.add_subparsers(dest="command", required=True)
    run = subparsers.add_parser("run-script", help="validate, then execute a motion script")
    run.add_argument("script")
    run.add_argument("--dry-run", action="store_true", help="force the in-memory mock backend")
    run.add_argument("--yes", action="store_true", help="required confirmation for backend=rtde")
    validate = subparsers.add_parser("validate-script", help="validate a script without opening a connection")
    validate.add_argument("script")
    subparsers.add_parser("show-config", help="print the resolved configuration")
    view = subparsers.add_parser("view", help="serve a browser 3D viewer for the ZMQ state stream")
    view.add_argument("--endpoint", default="tcp://127.0.0.1:5561",
                      help="ZMQ state publisher endpoint to subscribe to")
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
                host=args.http_host,
                port=args.http_port,
                model_dir=args.model_dir,
                dh=config.dh,
            )
        script = load_script(args.script)
        if args.command == "run-script" and args.dry_run:
            from dataclasses import replace
            config = replace(config, backend="mock")
        validate_script(script, config)
        if args.command == "validate-script":
            print(f"validated {len(script.steps)} steps; no robot connection opened")
            return 0
        if config.backend == "rtde" and not args.yes:
            raise Ur3eError("refusing real motion without --yes; review limits and clear the workspace")
        with Ur3eController(config) as controller:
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

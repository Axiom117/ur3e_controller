# ur3e_controller

Standalone UR3e motion-script executor for the Windows execution station. It can
run without the M-REx superproject; a future thin `adapters/ur3e_controller/`
TCP adapter can expose it as `IManipulatorDriver` without importing this module
into the macOS kernel process.

## Current scope

- YAML scripts: servo gating, joint PTP, Cartesian PTP, dwell.
- Mock backend for development and dry runs; no hardware required, with
  optional interruptible 10 ms real-time interpolation and UR3e FK/IK so joint
  and TCP state stay consistent.
- Whole-script validation before connecting: joint/Cartesian envelopes, speed,
  acceleration, finite values and strict script/config fields.
- Configurable UR3e DH table under `dh:` (`a`, `d`, `alpha` in metres and
  radians) used by forward/inverse kinematics; the example config holds the
  standard UR3e values, and the link-twist/default-zero structure required by
  the analytic IK is validated when loading the config.
- Periodic UR3e `ManipulatorState` publication over ZeroMQ.
- Read-only browser 3D viewer (`ur3e view`) consuming the existing ZMQ state
  stream over SSE. The server computes the seven link frames with the shared
  `kinematics` model and configured `dh:` table, so the page has no DH or FK
  logic of its own. The default view uses simple geometry; an optional CAD model
  made of per-link STL meshes can be loaded with `--model-dir`.
- RTDE adapter skeleton for `ur_rtde`, isolated behind a backend protocol.

Not yet implemented: HAL TCP `:6002`, trajectory queue/override, continuous
visual servoing, the M-REx kernel adapter, and remote protective-stop reset.
RTDE is **not hardware-verified**. It does not replace the UR teach pendant,
physical emergency stop, risk assessment or a supervised low-speed acceptance
procedure.

## Units (frozen module boundary)

| Quantity | Script, safety, public backend | UR RTDE boundary |
|---|---|---|
| Joint angles | rad | rad |
| Cartesian translation | mm | m |
| Cartesian rotation | rotation vector `[rx, ry, rz]`, rad | same |
| Joint speed / acceleration | rad/s, rad/s² | rad/s, rad/s² |
| TCP speed / acceleration | mm/s, mm/s² | m/s, m/s² |

Only `units.py` and `backends/rtde.py` convert units. Quaternion conventions are
not used here.

## Package layout

```text
src/ur3e_controller/
├── __init__.py          # public package exports
├── cli.py               # ur3e CLI entry point
├── config.py            # Config / MotionLimits / YAML loader
├── errors.py            # error hierarchy
├── units.py             # frozen mm/rad ↔ UR boundary types and helpers
├── core/                # script, validation, safety, controller
├── backends/            # RobotBackend protocol, mock, RTDE
├── kinematics/          # UR3e FK / IK / pose interpolation
├── state/               # ZMQ state mirror and publisher
└── viewer/              # read-only browser 3D viewer (HTTP/SSE + page + model manifest)
```

Public symbols remain available from the package root
(`from ur3e_controller import Ur3eController, ...`); subpackages group internal
responsibilities by layer.

## macOS development

Install [uv](https://docs.astral.sh/uv/) and Git, then:

```bash
uv sync --extra dev
uv run pytest
uv run mypy
uv run ur3e validate-script scripts/dry_run.example.yaml
uv run ur3e run-script scripts/dry_run.example.yaml
uv run ur3e --config configs/ur3e.example.yaml run-script scripts/dry_run.example.yaml
uv run ur3e view --endpoint tcp://127.0.0.1:5561 --http-port 8080
```

### Optional real UR3e CAD model

The browser cannot read STEP directly, and animation requires each rigid link
to be a separate mesh. Convert the downloaded UR3e STEP assembly into seven
binary STL files, one per link, then place them under `models/ur3e/` together
with `manifest.yaml` copied from `models/ur3e/manifest.example.yaml`.

With Fusion 360, no mates are required: group the imported solids/components
into the seven rigid links (`base`, `shoulder`, `upper_arm`, `forearm`,
`wrist_1`, `wrist_2`, `wrist_3`). For each link, align the component's local
origin with its distal DH frame (origin at the next joint center, +Z along that
joint axis) by moving the bodies inside the activated component, then use
`Save As Mesh` on that component (binary STL, one file). Component export uses
the component's own origin; exporting the top-level assembly instead preserves
the document origin and will make all links rotate around the wrong pivot.
Fixed alignment offsets can be corrected with `translation_m` /
`rotation_rpy_deg` in the manifest; multiple STL files may share the same
`frame`.

```text
models/ur3e/
├── manifest.yaml
├── base.stl
├── shoulder.stl
├── upper_arm.stl
├── forearm.stl
├── wrist_1.stl
├── wrist_2.stl
└── wrist_3.stl
```

The sample manifest maps links to the existing FK frames `0..6`, sets
`scale: 0.001` when STL coordinates are in millimetres, and exposes
`translation_m` / `rotation_rpy_deg` per link for alignment. The viewer renders
the meshes with WebGL and keeps the simple DH geometry as a fallback. Start it
with:

```bash
uv run ur3e view --endpoint tcp://127.0.0.1:5561 --http-port 8080 --model-dir models/ur3e
```

The STL files are tracked in git; the local `manifest.yaml` stays git-ignored,
and only the example manifest is tracked alongside it. If the model does not
appear, the viewer falls back to the simple geometry and logs the load failure
in the browser console.

The `--config ... run-script` command also publishes state on `tcp://0.0.0.0:5561`;
`view` serves the browser 3D viewer at `http://127.0.0.1:8080` and subscribes to
that stream.
Use a local copy of the example config and a free test port if another M-REx
publisher owns 5561. The default config opens no network publisher.

For a visible mock animation, set `mock_realtime: true` in a local copy of the
config before running the script, then start `ur3e view` in a second terminal
while the script is running. With `mock_realtime: false` (the default) steps
complete immediately and only the final states are published. The viewer is a
read-only consumer; it never sends motion commands and does not participate in
the safety gate.

## Windows execution station

Use 64-bit CPython 3.11 (recommended for this locked initial baseline), Git and
uv. In PowerShell:

```powershell
git clone <this-repository-url> ur3e_controller
Set-Location ur3e_controller
git switch main
uv python install 3.11
uv sync --extra dev --extra rtde --python 3.11
uv run pytest
uv run mypy
uv run ur3e validate-script scripts/dry_run.example.yaml
```

The lock resolves cross-platform dependencies; `ur-rtde==1.6.6` provides
CPython 3.11 Windows binary wheels. Do not install packages globally.

### Before moving the real robot

1. Copy `configs/ur3e.example.yaml` to an ignored local config, change
   `backend: rtde`, set the **robot's** IP, and replace all example limits with
   the measured experiment envelope. Keep the pendant in control and someone at
   the physical emergency stop.
2. Start with a **joint-only** script at very low speed and acceleration. Keep
   the first move small; verify signs, base/tool frames and clearances manually.
3. Check RTDE robot/safety modes and actual feedback against the installed
   PolyScope RTDE guide. `MOVING` needs a hardware acceptance check; do not infer
   it from a running program. `set_servo_enabled` is a software motion gate,
   not automatic power-on/brake-release. Power and protective-stop recovery are
   intentionally manual.
4. Do not start Cartesian moves until TCP orientation, tool frame and the Z
   clearance envelope are verified. A raw rotation vector is not a URScript
   angle-axis command or a quaternion.
5. `moveJ`/`moveL` block until each PTP motion completes. Ctrl+C initiates
   `stopJ`/`stopL` and cleanup, but is not a certified emergency stop.
6. `stop()` does not remove holding torque by default. Review
   `disable_servos_on_stop` before enabling it.

Run a real script only after an explicit review:

```powershell
uv run ur3e --config configs/ur3e.local.yaml run-script scripts/experiment.local.yaml --yes
```

Without `--yes`, the CLI refuses `backend: rtde`. `--dry-run` overrides the
backend to Mock and must be used for rehearsal.

## Script format

This is a module-private experiment format, not an L0 contract. See
`scripts/dry_run.example.yaml`:

```yaml
steps:
  - action: set_servo
    enabled: true
  - action: move_joints
    target: [0.0, -1.5707963268, 0.0, -1.5707963268, 0.0, 0.0]
    speed: 0.1
    acceleration: 0.2
    dwell_s: 0.2
  - action: move_tcp
    target: [100.0, -200.0, 300.0, 0.0, 0.0, 0.0]
    speed: 10.0
    acceleration: 50.0
  - action: set_servo
    enabled: false
```

## State mirror wire format

One **80-byte single-part** ZMQ message:

- bytes `0..15`: UTF-8/ASCII topic `manipulator/ur3e`, NUL-padded;
- bytes `16..79`: the L0 64-byte little-endian `ManipulatorState`;
- `device_id=2`; joints are rad; timestamps use the Windows monotonic clock;
- `seq` is the publisher sequence, not a cross-node timestamp.

Subscribers set `ZMQ_SUBSCRIBE` to `manipulator/ur3e` and `ZMQ_CONFLATE=1`, then
discard the 16-byte topic prefix before `ManipulatorState.from_bytes()`.
Single-part framing is required: multipart topic+frame messages do not work
with this conflate setup. Only the Windows robot state publisher should bind
`:5561`; a second publisher on that port will conflict.

## M-REx integration boundary

- No `kernel` imports and no `../../contracts` paths.
- `mrex-contracts` is pinned to the v0.1.0 commit in `pyproject.toml` and
  `uv.lock`, including wheel/resource support; standalone tests do not require
  the superproject.
- Future `adapters/ur3e_controller/` owns `manifest.yaml`, `IPlugin`,
  `IManipulatorDriver`, TCP framing, heartbeats and fallback integration.
- Future macOS orchestration sends waypoints; any deterministic high-frequency
  servo/interpolation loop must remain local to Windows, not cross the LAN.
- `runtime: python_inproc` applies to the future macOS adapter, not direct
  loading of this Windows module by the macOS kernel.

## Git workflow

This repository has a named `main` branch. When later mounted under
`M-REx/modules/ur3e_controller`, commit in this order:

1. `cd modules/ur3e_controller && git switch main`.
2. Commit and push the module's `main` branch first.
3. Return to the superproject, inspect `git submodule status`, then commit the
   new gitlink SHA and any adapter/bootstrap changes.

If the submodule shows detached HEAD, do not commit immediately:

```bash
git switch main
git pull --ff-only origin main
```

Only merge existing detached work deliberately. Never let the superproject's
`git submodule update` silently discard a submodule worktree containing
uncommitted changes. Synchronize the remote `main` with
`git submodule update --remote --merge` when intended; a normal update restores
the recorded SHA and may detach HEAD.

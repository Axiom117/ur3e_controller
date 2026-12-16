# ur3e CLI 命令大全

`ur3e` 是本项目的统一命令行入口，由 `src/ur3e_controller/cli.py` 定义。推荐通过
`uv run ur3e ...` 运行；已进入虚拟环境时也可以直接使用 `.venv/bin/ur3e ...`。

> 全局参数 `--config` 必须写在子命令**前面**：
> `uv run ur3e --config configs/ur3e.sim.yaml <子命令> ...`

## 命令总览

| 命令 | 作用 | 是否连接机器人 |
|---|---|---|
| `validate-script <script>` | 校验脚本结构、限位、速度/加速度，不建立连接 | 否 |
| `validate-session <session>` | 校验会话文件中的命名 waypoint 与命令，不建立连接 | 否 |
| `session <session>` | 交互式命名命令会话，等待操作者输入触发每条运动 | 是（按配置） |
| `show-config` | 打印解析后的完整配置（JSON） | 否 |
| `run-script <script>` | 校验并执行运动脚本（Mock 或 RTDE） | 是（按配置） |
| `monitor` | 常驻只读状态发布（Digital Twin） | 是（只读 RTDE） |
| `view` | 启动只读浏览器 3D 查看器 | 否（只订阅 ZMQ） |

全局参数：

```text
--config PATH    YAML 配置文件；不指定时使用安全默认值（backend=mock，无配置覆盖）
```

退出码：

| 退出码 | 含义 |
|---|---|
| `0` | 成功 |
| `2` | 配置/脚本/限位/硬件错误（`Ur3eError` 及其子类） |
| `130` | `Ctrl+C` 中断，已执行清理 |

---

## 1. validate-script

```bash
uv run ur3e --config <config.yaml> validate-script <script.yaml>
```

只读取并校验脚本，**不会连接机器人、不会发布状态**。检查内容：

- 脚本 YAML 结构、动作类型与字段白名单；
- 关节角范围、笛卡尔工作盒、旋转向量上限；
- 速度/加速度范围（必须为正且不超过配置上限）；
- 配置中的 DH 参数与限位定义是否合法。

常用示例：

```bash
# 默认 Mock 配置校验
uv run ur3e validate-script scripts/dry_run.example.yaml

# 用 URSim 配置的限位校验
uv run ur3e --config configs/ur3e.sim.yaml validate-script scripts/ursim.smoke.yaml

# 校验你当前修改的脚本
uv run ur3e --config configs/ur3e.sim.yaml validate-script scripts/dry_run.example_2.yaml
```

成功输出：`validated N steps; no robot connection opened`。

---

## 2. show-config

```bash
uv run ur3e --config <config.yaml> show-config
```

打印加载并补全默认值后的全部配置字段（JSON），用于确认 `host`、`backend`、
`state_publish_endpoint`、`state_rate_hz`、DH 与限位。

```bash
uv run ur3e show-config
uv run ur3e --config configs/ur3e.example.yaml show-config
uv run ur3e --config configs/ur3e.sim.yaml show-config
```

---

## 3. run-script

```bash
uv run ur3e --config <config.yaml> run-script <script.yaml> [选项]
```

先整脚本校验，再连接后端执行。动作按顺序执行，`move_joints` / `move_tcp`
为阻塞式运动（RTDE 下对应 `moveJ` / `moveL`）。

选项：

| 选项 | 说明 |
|---|---|
| `--dry-run` | 强制使用 Mock 后端并启用实时运动（`mock_realtime: true`），忽略配置中的 `backend` / `mock_realtime`；若 `monitor` 正在发布则从当前姿态起步，并发布到预览端点（主端点端口 + 1）；不需要 `--yes` |
| `--yes` | `backend: rtde` 时的强制确认门禁；不加会拒绝执行 |
| `--no-publish` | 不启动本地 `StateMirror`（例如已手动启动 `monitor` 时） |

行为说明：

- `state_publish_endpoint` 非空时，默认在本进程内启动 `StateMirror`，按
  `state_rate_hz` 发布 `tcp://0.0.0.0:5561`（配置决定）。
- 如果该端点已被占用（通常是 `ur3e monitor` 正在运行），会自动跳过本地
  `StateMirror` 并打印提示，继续复用外部发布者；也可用 `--no-publish` 显式关闭。
- `--dry-run` 可在 `monitor` 运行时执行：先订阅主端点读取 monitor 的最新帧，
  用其关节位置作为 Mock 起点，然后把模拟状态发布到端口 + 1 的预览端点
  （例如主端点 `5561` → 预览 `5562`）。若主端点没有发布者，则仍从零点起步。
- 脚本结束后控制器停止：断开 RTDE、停止本地状态发布（若由 `monitor` 发布则保持）。
- 当前 `Ur3eController` 中运动前必须先执行 `set_servo` 打开软件门禁（`enabled: true`）。

常用示例：

```bash
# Mock 默认配置（无硬件）
uv run ur3e run-script scripts/dry_run.example.yaml

# 使用示例配置（backend: mock, mock_realtime: true）
uv run ur3e --config configs/ur3e.example.yaml run-script scripts/dry_run.example.yaml

# 强制 Mock 干跑（即使配置指向模拟器/真机）
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --dry-run

# URSim 模拟器运行（需要先手动上电并 Unlock 抱闸）
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --yes

# 与常驻 monitor 配合：真实运行复用 monitor 流，无需 --no-publish
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --yes

# 与常驻 monitor 配合：dry-run 从 monitor 当前姿态起步并发布预览流
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --dry-run

# 显式不启动本地状态发布
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --yes --no-publish

# 真机运行（先核对限位与现场安全，Windows 执行站）
uv run ur3e --config configs/ur3e.local.yaml run-script scripts/experiment.local.yaml --yes
```

---

## 4. validate-session 与 session

适用于需要操作者手动完成微工具动作、UR3e 只在确认后执行固定工位切换的实验场景。
会话文件包含命名 TCP waypoint 和命名运动命令，操作者只输入命令名，不在终端输入位姿。

```yaml
waypoints:
  mesh_view:
    target: [100.0, -200.0, 300.0, 0.0, 0.0, 0.0]
    speed: 10.0
    acceleration: 50.0
  mesh_safe:
    target: [100.0, -200.0, 360.0, 0.0, 0.0, 0.0]
  glass_view:
    target: [100.0, -150.0, 300.0, 0.0, 0.0, 0.0]
commands:
  to_glass: [mesh_safe, glass_safe, glass_view]
  to_mesh: [glass_safe, mesh_safe, mesh_view]
```

字段：

- `waypoints.<name>.target`：TCP 目标 `[x, y, z, rx, ry, rz]`，mm + 旋转向量 rad；
- `speed`（默认 20 mm/s）、`acceleration`（默认 100 mm/s²）；
- `commands.<name>`：waypoint 名称的有序列表；命令名不能为保留字
  `status`/`help`/`quit` 等。

```bash
# 只校验，不连接机器人
uv run ur3e --config <config.yaml> validate-session scripts/session.example.yaml

# 交互会话（Mock 无需 --yes；RTDE 必须 --yes）
uv run ur3e --config <config.yaml> session scripts/session.example.yaml
uv run ur3e --config configs/ur3e.sim.yaml session scripts/session.local.yaml --yes
```

会话行为：

- 连接前一次性校验所有 waypoint 的包络、速度与加速度；
- 建立一次连接，启动时打开 servo 门禁，并在命令之间保持连接和当前位置；
- 输入 `help` 查看命令列表，`status` 打印当前 TCP/关节状态，`quit`/`q` 结束会话；
- 输入命令名执行对应 waypoint 序列，完成后等待下一条输入；
- 支持与 `run-script` 相同的 `--dry-run`、`--yes`、`--no-publish`；
- 运动失败时以退出码 `2` 结束会话并保持当前位置，不会继续执行后续运动。

---

## 5. monitor

```bash
uv run ur3e --config <config.yaml> monitor
```

常驻的**只读状态镜像（Digital Twin）**：

- RTDE 模式下仅创建 `RTDEReceiveInterface`，不创建 `RTDEControlInterface`；
- 不发送任何运动命令，不打开运动门禁；
- 按 `state_rate_hz` 采样并持续发布状态到 `state_publish_endpoint`；
- 需要配置中存在非空的 `state_publish_endpoint`，否则报错退出；
- 前台运行，`Ctrl+C` 停止并清理连接（每次需要手动启动；没有内置 daemon/后台模式）。

```bash
uv run ur3e --config configs/ur3e.sim.yaml monitor
# 输出示例：
# ur3e monitor: connected to 127.0.0.10; publishing state on tcp://0.0.0.0:5561 at 50 Hz (Ctrl+C to stop)
```

启动后即使机械臂由 URSim/PolyScope X 界面手动移动，`ur3e view` 也会持续更新。
`run-script` 与此 monitor 使用同一配置同时运行时，会自动复用 monitor 的发布流。

常用组合：

```bash
# 终端 1：常驻状态镜像
uv run ur3e --config configs/ur3e.sim.yaml monitor

# 终端 2：只读 3D 查看器
uv run ur3e view --endpoint tcp://127.0.0.1:5561 --http-port 8080

# 终端 3：执行脚本
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --yes
```

> 当前 `monitor` 是前台常驻进程，每次需要在新终端手动执行（或自行用 shell alias /
> tmux / launchd 托管）；本次没有增加内置后台运行选项。

---

## 6. view

```bash
uv run ur3e view [选项]
```

启动只读浏览器 3D 查看器，通过 SSE 接收 ZMQ 状态流并显示机械臂姿态。
查看器**只订阅 ZMQ，不直接连接机器人，不发送运动命令**。

选项：

| 选项 | 默认值 | 说明 |
|---|---|---|
| `--endpoint` | `tcp://127.0.0.1:5561` | 要订阅的 ZMQ 状态发布端（应指向本地 PUB） |
| `--preview-endpoint` | 主端点端口 + 1 | 要订阅的 dry-run 预览端点 |
| `--http-host` | `127.0.0.1` | 查看器 HTTP 监听地址 |
| `--http-port` | `8080` | 查看器 HTTP 端口 |
| `--model-dir` | 无 | 加载逐连杆 STL 模型目录（需含 `manifest.yaml`） |

全局 `--config` 用于提供 DH 参数与 TCP 定义；不指定时使用内置标准 UR3e DH
和零偏移的 `Tool_flange` TCP。配置中的 `tcp.offset_mm` / `tcp.rotation_deg`
对应 PolyScope TCP Offset 的 X/Y/Z（mm）与 RX/RY/RZ（旋转向量，度）。viewer
会将 TCP 坐标轴、轨迹和 HUD 位置显示在法兰坐标（DH frame 6）按该偏移变换后的位置；
`move_tcp` 的目标也是该 TCP 坐标系下的位姿（Mock 在正逆运动学中应用偏移，
RTDE 在连接时通过 `setTcp` 将配置偏移设为当前 TCP）。

常用示例：

```bash
# 基本启动（Mock 或 RTDE 发布端通用）
uv run ur3e view --endpoint tcp://127.0.0.1:5561 --http-port 8080

# 换端口
uv run ur3e view --endpoint tcp://127.0.0.1:5562 --http-port 8081

# 加载真实 UR3e STL 模型
uv run ur3e --config configs/ur3e.sim.yaml view \
  --endpoint tcp://127.0.0.1:5561 --http-port 8080 --model-dir models/ur3e
```

浏览器打开：`http://127.0.0.1:8080`。

查看器同时订阅主状态流与预览流（默认主端点端口 + 1）。dry-run 活动期间，
画面会定格一个纯色半透明的实时机械臂模型表示当前姿态，并用另一个可动的
机械臂模型显示 dry-run 的模拟运动；预览流停止约 2 秒后预览模型自动消失，
恢复显示实时状态。

显示参数集中在 `src/ur3e_controller/viewer/configs/display.yaml`：机械臂逐连杆
颜色（viewer 唯一颜色来源，忽略 `manifest.yaml` 中的 color）、dry-run ghost 颜色/透明度、轨迹、网格、TCP/世界坐标轴和初始
相机参数。页面每次请求 `/` 时都会重新读取该 YAML，修改后刷新浏览器即可生效，
无需重启 viewer；配置错误时页面返回 500 并提示具体字段。

---

## 常用工作流

### 1. Mock 本地开发（无硬件）

```bash
uv sync --extra dev
uv run pytest
uv run mypy
uv run ur3e validate-script scripts/dry_run.example.yaml
uv run ur3e --config configs/ur3e.example.yaml run-script scripts/dry_run.example.yaml
```

### 2. 连接 URSim（macOS，PolyScope X 10.14.0 / UR3e）

```bash
# 首次或重启 Mac 后添加回环别名
sudo ifconfig lo0 alias 127.0.0.10 up

# 安装 RTDE 绑定
uv sync --extra dev --extra rtde

# 启动 URSim 默认实例（桌面版可用 Simulators 窗口 Start 或 `ursim --start`）
# 然后在 PolyScope X 窗口手动 Power On -> Unlock
uv run ur3e --config configs/ur3e.sim.yaml validate-script scripts/ursim.smoke.yaml
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --yes
```

URSim 相关配置：

- 默认实例地址：`127.0.0.10`（RTDE 端口 `30004`）
- 命名实例 `test_1`：`127.0.0.11`
- 仅在模拟器启动时绑定别名；若先启动模拟器后加别名，需要 Stop/Start 或重启 URSim
- PolyScope X 没有 `:29999` Dashboard，上电/松抱闸只能在界面手动操作

### 3. Digital Twin（手动移动也同步到 Viewer）

```bash
# 终端 1：常驻只读状态发布（每次手动启动，Ctrl+C 停止）
uv run ur3e --config configs/ur3e.sim.yaml monitor

# 终端 2：只读 Viewer
uv run ur3e view --endpoint tcp://127.0.0.1:5561 --http-port 8080

# 终端 3（可选）：运行脚本；若 monitor 占用 5561 会自动复用
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --yes

# 或者运行 dry-run 预览：从 monitor 当前姿态起步，叠加显示半透明当前模型与模拟运动
uv run ur3e --config configs/ur3e.sim.yaml run-script scripts/ursim.smoke.yaml --dry-run
```

### 4. 真机运行（Windows 执行站）

```powershell
uv sync --extra dev --extra rtde --python 3.11
uv run ur3e --config configs/ur3e.local.yaml validate-script scripts/experiment.local.yaml
uv run ur3e --config configs/ur3e.local.yaml run-script scripts/experiment.local.yaml --yes
```

真机配置必须把示例限位替换为实测包络，保持示教器可控并有人在物理急停旁；
`--dry-run` 只能用于预演，不要用于真机。

---

## 配置文件与脚本速查

仓库内现有文件：

| 路径 | 说明 |
|---|---|
| `configs/ur3e.example.yaml` | Mock 示例配置（`backend: mock`，含标准 UR3e DH 与示例限位） |
| `configs/ur3e.sim.yaml` | URSim 配置（`backend: rtde`，`host: 127.0.0.10`，发布 5561） |
| `configs/*.local.yaml` | 本地私有配置（已加入 `.gitignore`） |
| `scripts/dry_run.example.yaml` | 基本 Mock 脚本（set_servo / move_joints / set_servo） |
| `scripts/dry_run.example_2.yaml` | 当前实验脚本（set_servo / move_tcp / set_servo） |
| `scripts/dry_run.homing_state.yaml` | 归位状态示例脚本 |
| `scripts/session.example.yaml` | 交互式命名 waypoint/命令会话示例 |
| `scripts/ursim.smoke.yaml` | URSim 冒烟脚本（初始位 → TCP 抬升 50 mm） |

脚本字段与单位见 [README.md](README.md) 的 “Script format” 与 `scripts/dry_run.example.yaml`：

- 关节角：`move_joints` 可用 `target`（`rad`）或 `target_deg`（度），二者只能填一个
- 笛卡尔位置：`mm`；旋转：旋转向量 `[rx, ry, rz]`，`rad`
- 速度/加速度：关节 `rad/s`、`rad/s²`；TCP `mm/s`、`mm/s²`

## 最短记忆版

```bash
# 校验（不连机器人）
uv run ur3e --config CONFIG validate-script SCRIPT

# 看配置
uv run ur3e --config CONFIG show-config

# 跑脚本（Mock 加 --dry-run；RTDE 加 --yes）
uv run ur3e --config CONFIG run-script SCRIPT [--dry-run] [--yes] [--no-publish]

# 交互会话（人工触发命名命令）
uv run ur3e --config CONFIG validate-session SESSION
uv run ur3e --config CONFIG session SESSION [--dry-run] [--yes] [--no-publish]

# 常驻只读状态（手动启动，Ctrl+C 停止）
uv run ur3e --config CONFIG monitor

# 启动只读 Viewer
uv run ur3e view --endpoint tcp://127.0.0.1:5561 --http-port 8080 [--preview-endpoint tcp://127.0.0.1:5562] [--model-dir models/ur3e]
```

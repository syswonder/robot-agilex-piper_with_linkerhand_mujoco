# 标准 `robonix-ros:humble` 镜像复测报告（2026-12-30）

对应任务：在**上游标准镜像 tag `robonix-ros:humble`** 上完成安装并全面复测；同时确认 [robonix#547](https://github.com/syswonder/robonix/issues/547) 三项修复在标准镜像、无 `PYTHONPATH` 补丁的真实链路中仍然成立。

> 结论：**通过**。本机 arm64 已准备好标准标签镜像 `robonix-ros:humble`，容器内 `bridge` + `robot_state_publisher` 以配置的非 root UID:GID 运行；真实标准镜像下宿主 ROS 2 收齐 17 个真实关节、动态 TF、`/sim/task_objects`；通过真实 `rbnx 1.1.0`（atlas/executor/pilot/soma/liaison + `piper_linker_arm` primitive + `piper_linker` skill）自然语言下发“把红色方块放到右边”完成抓取+放置，最终状态 `SUCCEEDED`。

## 1. 标准镜像准备（arm64）

测试主机为 aarch64，本机原先没有可拉取的 arm64 `robonix-ros:humble` 预构建镜像，但已有上游官方 `ros:humble-ros-base`（Humble）。因此以官方基础镜像为起点，用仓库自己的首装流程补齐 bridge 依赖并固化到标准 tag；这是**本机初始化后的标准标签镜像**，不冒充上游发布的预构建产物。

执行摘要：

```bash
docker tag ros:humble-ros-base robonix-ros:humble
docker run -d --name robonix-ros-humble --net host --ipc host \
  --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD:/workspace/mujoco" \
  -v "<robonix 源码路径>/pylib:/robonix/pylib:ro" \
  robonix-ros:humble sleep infinity
CONTAINER=robonix-ros-humble bash ros/run_bridge.sh --setup-only   # 退出码 0
```

- 首次 `--setup-only` 失败并定位为权限问题：容器按设计以 `1000:1000` 运行，而脚本直接 `docker exec "$CONTAINER" apt-get ...`，报 `E: List directory /var/lib/apt/lists/partial is missing. - Acquire (13: Permission denied)`。已修复为仅首装依赖用 `docker exec -u 0`（apt 加 `DEBIAN_FRONTEND=noninteractive`）；实际 bridge/RSP 仍以 `1000:1000` 运行。
- 首装安装 `python3-pip`，以及 `websockets 16.1.1`、`grpcio 1.86.1`、`protobuf 7.37.1`、`fastmcp 3.4.18`（以及依赖）。`docker commit` 后镜像：tag `robonix-ros:humble`，image id `079c7d4049e8`，大小约 1.27 GB（未装前约 1.13 GB），arch `arm64`，镜像 digest `sha256:079c7d4049e802281ffe173b1065fe1abe4495d7d114897709fca52b2831d448`。
- 全新一次性非 root、`--net none` 容器冒烟：`python 3.10.12`，上述四个 Python 依赖均可导入，`ros2 pkg prefix robot_state_publisher` 成功，`curl` 存在。
- 运行容器 `robonix-ros-humble` inspect：image `robonix-ros:humble`、`IpcMode=host`、`NetworkMode=host`、user `1000:1000`、`HOME=/tmp` 可写；挂载 `/workspace/mujoco` 读写、`/robonix/pylib` 只读。实测 `/robonix/pylib/robonix-api` 可读，primitive 可导入真实发布包，无需临时 `PYTHONPATH` 替身。

## 2. 隔离端口的真实标准容器回归

本机同时运行其他人的 `robonix` 实例（其 atlas:50051 等已占用），本次**未停止或改动其他人的进程**。我方使用仓库原生仿真 `:18010`、bridge `:8775/:8776`、`ROS_DOMAIN_ID=67`，并用一份仅用于隔离端口的临时 manifest（`atlas:50151`、`executor:50161`、`pilot:50171`、`liaison:50181`、`soma:50191`，去掉会冲突的 gateway，`sim_url=http://127.0.0.1:18010`）；回归后临时 manifest 已删除，仓库正式 manifest 未改为测试端口。

### 2.1 启动、身份与 ROS 2 数据面

- `CONTAINER=robonix-ros-humble bash ros/run_bridge.sh --setup-only`：`[bridge] setup done`，rc 0；bridge/RSP 启动成功，`GET :8776/health`：`ok=true, runtimeConnected=true, backend=native, environment=piper_linker_desktop`，`lastFrameAgeSec≈0.03` 且 `frames.state` 持续增长。
- 容器内进程以 `uid=1000 gid=1000 HOME=/tmp` 运行；`bridge_node.py`、`ros2 run robot_state_publisher` 与 `robot_state_publisher` 均来自标准镜像的真实 ROS 2 路径。RSP 日志里 #547 的 KDL 根惯性告警计数为 `0`，解析到 `base_link_dummy/base_link/link1…`，`/tmp/rsp.log` 不再是空壳。
- 宿主机原生 `rclpy` 探针（5 s 窗口，域 67）：
  - `/joint_states` **141 帧**；关节名恰为 **17 个**真实机器人关节：`joint1..joint6` + 灵巧手 11 关节（thumb yaw/pitch/ip、index/middle/ring/pinky 的 mcp_pitch/dip）。**没有 `task_red_cube_free` 等伪关节，也没有 `task_*_free`**。
  - `/arm/end_pose` **140 帧**，样本 `[0.07273, 0.00142, 0.20252]`。
  - `/tf` **70 帧 / 70 个不同时间戳 / 17 种父子对**，`/tf_static` 1 条，含 `base_link_dummy→base_link` 与 `link6→rh_hand_base_link`；动态树真实发布。
  - `/sim/task_objects` **140 帧**。

### 2.2 `/sim/task_objects` 真实、字段完整、随状态更新

- ROS `/sim/task_objects` 收到的数组与同刻 HTTP `GET /state.objects` 逐字段（10 字段：`name/label/color/shape/position/quaternion/size_m/on_table/grasped/geom_type`）一致。
- 初始三物体：红 `[0.555,-0.255,0.0449]`、绿 `[0.555,-0.075,0.0449]`、蓝 `[0.555,0.105,0.0449]`，均 `on_table=true, grasped=false`；不是 `[]`。
- 真实通过 HTTP 下发抓取红块（run_id `1a087d11`）：状态由 `RUNNING`→`SUCCEEDED`（`已抓起红色方块`），ROS 端共 1018 条消息、486 条不同动态状态；红块 `grasped=true` 后位置/高度持续变化，最终 ROS 与 HTTP 均为 `[0.1502,-0.0047,0.1277], on_table=false, grasped=true`。
- 随后真实放置右侧（run_id `62dbdaf6`）：`RUNNING`→`SUCCEEDED`（`已把红色方块放到右侧`），期间 820 条 `task_objects`；最终红块 ROS/HTTP 均 `[0.4047,-0.1898,0.0449], on_table=true, grasped=false`，绿/蓝仍为初始位姿未抓取。
- 真实连续运动探针（run_id `d0e06d08`，抓绿色长方体）：`RUNNING`→`SUCCEEDED`；35 s 内 `/joint_states` 792 帧、六轴向量 784 种不同值；`/arm/end_pose` 791 帧、781 种不同值，xyz 范围 min `[0.07273,-0.0629,0.11326]` → max `[0.45362,0.00296,0.37199]`；`/tf` 397 帧、247 种样本。说明 ROS 数据不是静态占位。

### 2.3 负例与真实全栈 rbnx 1.1.0 任务

- 负例：用同一新镜像启动临时容器 `piper-std-neg-ipc`，仅 `--net host --user 1000:1000 -e HOME=/tmp`、故意不 `--ipc host`，`ros/run_bridge.sh --setup-only` 退出码 1，明确报 `IPC mode: private (需要 host)`并给重建命令；临时负例容器已删除。
- 全栈：`rbnx 1.1.0 (235dc1ec, built 2026-12-28)`，`rbnx boot --no-update-check -f <隔离端口临时manifest>` 启动成功，日志列：atlas、executor、soma、**`piper_linker_arm ACTIVE`**、pilot（deepseek-flash）、liaison、**`piper_linker INACTIVE`**，最终 `✓ 5 component(s) up`；primitive 日志显示真实 `rclpy backend started` 并完成 `REGISTERED→INACTIVE→ACTIVE`，无 Python 替身/无临时路径补丁。
- 在真实 TUI `rbnx chat --server 127.0.0.1:50151` 同一会话交互验证（pexpect 实际操作）：
  1. 输入“你有哪些技能”：完成 `read_capability_doc` + `manipulation_list_skills`，返回 8 项技能清单（列表/抓取/放置/手势/臂姿态/单关节/状态/复位），plan `4896-1 Succeeded`。
  2. 输入“把红色方块放到右边”：Pilot 规划 `scene_query`→`pick_object`→`place_object`，Executor 计划 `4896-4` `Succeeded`，`duration_ms=64430`（抓取+放置）。最终 `/state.task = {known:true,state:"SUCCEEDED",detail:"已把红色方块放到右侧",run_id:"454b4779"}`；红块 `[0.3994,-0.1951,0.0449], on_table=true, grasped=false`（距右侧目标 `(0.40,-0.20)` 约 5 mm），绿/蓝保持初始。期间 bridge `/health` 仍 `ok=true/runtimeConnected=true`，`frames.state` 增长至 13598。
- 全栈运行期发现并修复当前 `robonix-api 1.1.0` 兼容问题：新版 SDK 对重复 MCP tool name 直接抛 `ValueError: MCP tool name 'status' ... conflicts with already registered contract ...pick_object...`（`place_object/status`、`place_object/cancel` 与 pick 的同 leaf）。skill 已将两个 companion 改为官方同-leaf **aliases**：`@skill.mcp(".../pick_object/status", aliases=(".../place_object/status",))`、cancel 同理，只注册一次工具但声明全部 4 个契约。修复后 `piper_linker` 正常启动（`INACTIVE` 待 Executor lazy activate），actual task 中异步状态/取消 companion 全部工作。

## 3. 本次一并修复/改进

1. **容器名统一**：`start.sh`、`stop.sh`、`ros/run_bridge.sh`、`scripts/start-primitive.sh`、`scripts/stop-primitive.sh`、`robonix_manifest.yaml`、`primitives/arm/package_manifest.yaml`、README 中残留的旧本机定制名统一为上游 `robonix-ros-humble`/`robonix-ros:humble`。
2. **首装权限**：`ros/run_bridge.sh` 仅在 apt/pip/dpkg 等首装步骤 `docker exec -u 0`，运行期仍非 root；实测 `--setup-only` 默认成功。
3. **README 镜像说明**：补充 arm64 本地初始化标准 tag 的可复现步骤、首装与运行身份说明，以及主 `docker run` 命令的 `/robonix/pylib:/robonix/pylib:ro` 挂载（全栈 primitive 导入真实发布包所需）。
4. **`robonix-api 1.1.0` MCP alias 兼容**：`skills/piper_linker/piper_linker/main.py` 异步 companion 去重为 aliases，保持 4 个契约全声明。
5. **回归测试**：`tests/test_issue547_regression.py` 增加旧容器名回归断言、首装 `-u 0` 契约断言、skill 中重复 MCP 注册已改 aliases 的断言。测试结果见下方清理前最终执行。

## 4. 已知但不阻塞的提示

- `rbnx boot` 对 primitive/skill 的 capability `missing transport` 警告及 `declares no capability transports` 是本次测试前已有的 manifest 元数据警告；实际 primitive ACTIVE、skill 注册和任务均正常。
- 运行 boot 时工作树含未提交改动，rbnx 显示 `cached checkout has uncommitted changes` 警告；这是测试时状态，最终改动提交后消失。
- 只读 `pylib` 挂载、其他用户实例占默认端口属于本机环境，不是镜像问题。

## 5. 最终自动化检查与清理

- `bash -n start.sh stop.sh ros/run_bridge.sh scripts/start-primitive.sh scripts/stop-primitive.sh`：通过。
- `.venv/bin/python -m unittest discover -s tests -p 'test_issue547_regression.py' -v`：**5/5 OK**（含新增容器契约/alias 断言；最终结果在提交前复跑）。
- `git diff --check`：通过。
- 清理：停止本次隔离端口 rbnx boot、容器内本次 bridge/RSP 和仿真测试进程；删除临时隔离 manifest 与临时负例容器；保留本地标准镜像 `robonix-ros:humble` 和同名运行容器（`sleep infinity`）供 `start.sh`/`ros/run_bridge.sh` 直接使用。未停止、未修改同机其他用户进程。

> 2026-12-30 初版 [issue547 回归报告](issue547_regression_20261230.md)中“当时只能用现有 Humble 替身镜像测试”的局限，已由本报告的标准镜像实测覆盖。

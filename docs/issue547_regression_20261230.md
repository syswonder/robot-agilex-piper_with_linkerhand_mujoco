# robonix#547 修复与回归报告（2026-12-30）

对应上游问题：<https://github.com/syswonder/robonix/issues/547>。核查发现三项问题在本仓库均真实存在，本次修复并回归如下。

## 修复内容

| # | 问题 | 修复 |
|---|---|---|
| 1 | 容器仅 `--net host`，FastDDS 默认 SHM 不能跨私有 IPC namespace；宿主能发现话题但收不到数据，RSP 无输入导致无 TF | `README.md`、`start.sh` 的创建命令统一为 `--net host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp`。`ros/run_bridge.sh` 启动前检查 `HostConfig.IpcMode=host`、容器与宿主 UID/GID 相同、容器内 `HOME` 非空可写；不满足立即报错并给出重建命令。 |
| 2 | `/sim/task_objects` 永远发布 `[]` | `bridge_client.py` 支持 `objects_fn`，在持锁构建 state 帧时调用 `Manipulator.scene_objects()` 透传 3 个物体的实时名称、标签、颜色、形状、位置、四元数、尺寸、是否在台面、是否被抓取、几何类型。`server.py` 启动 bridge client 时注入 `manipulator.scene_objects`。 |
| 3 | URDF 根 `base_link` 自带 `<inertial>`，KDL 报根惯量告警 | `urdf/make_urdf.py` 与已提交的右手 URDF 新增无质量固定根 `base_link_dummy`，经 `base_link_dummy_joint` 连接原 `base_link`；原惯量（mass=1.02）、几何、link/joint 名称与运动学保持不变。 |

## 回归环境

- 主机：`nvidia`，UID:GID `1000:1000`，ROS 2 Humble；原生仿真使用仓库 `.venv/bin/python`，测试端口 `18010`、WebSocket `8775/8776`、`ROS_DOMAIN_ID=77`、`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`。
- 容器：本次回归时，文档仍引用旧的本机定制标签 `robonix-ros:humble-wyh`，而本机没有该镜像；因此实际容器回归使用同机已有 `robonix-nx-minimal:rollback-c95ae5e0`（同样是 Humble、带 `robot_state_publisher`）作为运行替身。为补偿替身与正式镜像的依赖位置差异，仅本次测试给容器额外设置 `PYTHONPATH=/home/nvidia/.local/lib/python3.10/site-packages`；这不是产品代码要求。
- 镜像名后续处理：仓库的启动脚本与文档已统一改为上游通用标签 `robonix-ros:humble`。**本节的容器结果来自 Humble 替身镜像**，不代表标准镜像已在上文回归中实际运行。该局限已由后续补充解决：标准标签镜像已在本机 arm64 初始化，并以真实 `/robonix/pylib` 挂载、无临时 `PYTHONPATH` 补丁完成标准镜像 + 全栈复测，详见 [标准镜像回归报告（2026-12-30）](standard_image_regression_20261230.md)。

## 回归结果

### 1. Docker IPC/用户前提

- 用仅有 `--net host` 的临时容器执行 `ros/run_bridge.sh`：退出码 `1`，预检明确报告 `IPC mode: private (需要 host)`，并打印包含 `--ipc host`、`--user "1000:1000"`、`-e HOME=/tmp` 的重建命令，未继续启动。
- 用 `--net host --ipc host --user 1000:1000 -e HOME=/tmp` 创建临时容器并运行修改后的 `ros/run_bridge.sh`：退出码 `0`，容器内 bridge 与 `robot_state_publisher` 均启动，bridge `/health` 为 `ok=true`、`runtimeConnected=true`。
- 在**宿主机**用原生 `rclpy` 探针订阅容器发布的 topic：收到 `/joint_states`（17 个机器人关节，无 `task_*_free` 伪关节）、`/arm/end_pose`、`/tf` 340+ 条变换；`/tf_static` 含 `base_link_dummy → base_link` 与 `link6 → rh_hand_base_link`，动态树含 `base_link → link1 → …` 与手指链。容器发布的 ROS 数据确实跨到了宿主。

### 2. `/sim/task_objects` 真实且实时

- 宿主通过 ROS `/sim/task_objects` 收到的 JSON 数组含：
  - `task_red_cube`（红色方块）`position=[0.555, -0.255, 0.0449]`，`on_table=true`，`grasped=false`；
  - `task_green_box`（绿色长方体）`position=[0.555, -0.075, 0.0449]`；
  - `task_blue_cylinder`（蓝色圆柱）`position=[0.555, 0.105, 0.0449]`。
  逐字段与同刻 `GET /state.objects` 一致，不再是 `[]`。
- 实时更新回归：通过 HTTP 发起抓取红色方块后，宿主 ROS 收到该对象随仿真变化的消息，在任务 `RUNNING` 时观察到 `position=[0.5369, -0.2474, 0.0629]`、`on_table=false`、`grasped=true`；该任务随后状态为 `SUCCEEDED`。

### 3. URDF 根惯性告警

- 旧版 URDF（`HEAD`）启动 `robot_state_publisher`，日志复现告警：
  `[kdl_parser]: The root link base_link has an inertia specified in the URDF, but KDL does not support a root link with an inertia.`
- 新 URDF 在容器内启动 `robot_state_publisher`：`/tmp/rsp.log` 中该告警出现次数为 `0`；解析到 `base_link_dummy`、`base_link`、`link1…`，TF 发布正常。启动日志仍有 ROS 2 自带“用位置参数传 URDF 的向后兼容 fallback”提示，与本 issue 的 KDL 根惯量告警无关。

### 自动化单测

` .venv/bin/python -m unittest discover -s tests -p 'test_issue547_regression.py' -v`：4/4 通过。覆盖 state 帧真实 objects 透传、无 objects_fn 时协议兼容、URDF 无质量虚拟根与原 `base_link` 惯量保留、Docker 预检/文档约束。

## 清理

临时容器、临时仿真/ROS 探针进程均已停止并删除；未改动同机其他人的 `robonix-nx-minimal` 容器。此修复不改变已有物体运动/抓取算法。

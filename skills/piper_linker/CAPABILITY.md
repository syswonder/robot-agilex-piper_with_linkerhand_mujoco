# piper_linker — Piper + LinkerHand O6 (右) MuJoCo 仿真本体

工作台式抓放场景：台面上有 3 个任务物体和 3 个放置区标记，两台相机观察工作区。

## 能做什么

| Capability | 输入 | 说明 |
|---|---|---|
| `robonix/skill/manipulation/list_skills` | — | 技能清单（中文名 + 调用示例）。回答“你有哪些技能” |
| `robonix/skill/manipulation/scene_query` | query(可选) | **桌面上有什么**：物体名/颜色/形状/世界坐标、是否在手上、可放置区 |
| `robonix/skill/manipulation/pick_object` | target | **抓起来**。异步：立即返回 `run_id`，executor 自动轮询 `/status` |
| `robonix/skill/manipulation/place_object` | location | **放到指定位置**。异步，同上 |
| `robonix/skill/manipulation/hand_gesture` | gesture | 灵巧手手势：`open` 张开 / `fist` 握拳 / `point` 食指 / `peace` 比耶 / `ok` / `thumb` 点赞 |
| `robonix/skill/manipulation/arm_pose` | pose | 臂姿态：`home` 初始 / `forward` 前伸 / `side` 侧伸 / `low` 低位 |
| `robonix/skill/manipulation/set_joint` | joint, value | 单关节目标（弧度）。臂 `joint1..joint6`；手 `rh_thumb_cmc_yaw` / `rh_thumb_cmc_pitch` / `rh_{index,middle,ring,pinky}_mcp_pitch` |
| `robonix/skill/manipulation/sim_state` | — | 状态摘要 + 原始 JSON |
| `robonix/skill/manipulation/sim_reset` | — | 复位到 keyframe home（物体也回初始位） |

`pick_object` / `place_object` 各自注册了 `<id>/status` 与 `<id>/cancel`，
Executor 据此把它们判定为**异步能力**：调用立刻返回，后台执行，每 2s 轮询一次
状态直到 `SUCCEEDED`/`FAILED`。调用方不要自己轮询，也不要重复下发。

## 场景里的物体与放置区

| 物体 id | 中文名 | 形状 |
|---|---|---|
| `task_red_cube` | 红色方块 | 5×5×9cm 长方体 |
| `task_green_box` | 绿色长方体 | 5×5×9cm 长方体 |
| `task_blue_cylinder` | 蓝色圆柱 | Ø5×9cm 圆柱 |

`target` 支持中文名、英文名、颜色词（如 `红色方块` / `red cube` / `蓝色` / `blue`）。

放置区：`left`(左侧) / `center`(中间) / `right`(右侧)，对应台面上三块彩色标记。

## 输入输出单位和 frame

- 所有角度均为**弧度**，与 MJCF joint range 一致；
- 手部 6 个驱动通道取值即关节角（0=张开，上限见各关节 range）；
- 位置在世界系（原点在臂底座），单位米；末端位姿取 `rh_hand_base_link` 原点。

## 实现方式

Skill 只做 MCP ↔ HTTP 的翻译，调用 `piper_linker_sim` 的 HTTP API：

```
GET  /objects                 桌面物体清单 + 放置区
GET  /camera/{name}/frame.jpg 相机快照 (JPEG)
GET  /camera/{name}/info      内参 K / 外参 (position, rotation)
POST /manipulation/pick       {target}       → {accepted, run_id, message}
POST /manipulation/place      {location}     → {accepted, run_id, message}
GET  /manipulation/status     ?run_id=<id>   → {known, state, detail}
POST /manipulation/cancel
GET/POST /state /control /sim
```

相当于指南中的“Native MuJoCo + 薄适配器”路线，把 HTTP API 当作 Bridge 边界。
运动学、抓取姿态、失败判定全部在仿真进程内（`piper_linker_sim/manipulation.py`），
对应真机部署里“skill 调 SDK/驱动（臂走 CAN，右手 O6 走 Modbus），驱动负责运动”的分工。

## 抓取是怎么实现的（重要）

- **运动**：臂 6 关节逆解用阻尼最小二乘 + 线搜索 + 随机重启；耗时求解在后台线程异步
  进行，不阻塞物理步进。解出目标关节向量后不再逐航点恒速 slew/逐点刹停，而是用
  带起终点速度零/加速度零五次时间缩放的 C2 关节轨迹：单段为五次多项式，多路点用
  夹持三次样条，按 `ARM_VEL*`/`ARM_ACCEL*`（空载/带物分别配置）预算最短时长。
  `MoveArm`、`GoHome`、`_cartesian_move` 均走同一 `ArmTrajectory`；终点仍等物理
  关节位置与速度（默认 `tol=0.035 rad`, `vtol=0.03 rad/s`）收敛后再进入下一关键点。
  抓取融合“接近高位→低位”连续弧线、放置融合“转移高位→下放低位”连续弧线；
  低位掌心对位、合手、触觉判定、搬运复核和落位验收仍保留。手腕在 home 位姿是
  奇异位形（j4/j6 轴共线），所以不用雅可比伺服。位置执行器在腕部（kp=10/40）
  带负载有 0.03~0.07 rad 稳态误差，抓取前
  会做一次**笛卡尔闭环对准**（量掌心实际位姿，把误差补到指令上再走一遍，收敛到
  1~8mm）—— 不补这一下，指尖要么悬在物体外 15mm（看着像隔空吸物），要么插进去 10mm。
- **抓取姿态与序列**：与真机 `catch_with_linker_hand_flat.py` 的 direct_down 模式
  逐步对应：原地把腕部定成平抓朝向（`pin_wrist_in_place`）→ 张手 → 到抓取点正上方
  → 垂直下降到抓取高度 → 掌心闭环对准 → 握拳（`close_fist`）→ 触觉判定
  （`check_grasped`）→ 原姿态垂直抬起 → 核对物体是否跟手。全程掌面放平、不翻腕。
- **抓持就是手指摩擦夹持**：指关节位置伺服（kp=20，力矩上限 0.1Nm ≈ 2.5N 指尖力）
  合拢时被物体挡住，停在半路压出法向力，靠摩擦把物体提起来。物理解算全程开着、
  物体碰撞全程参与，**没有任何吸附或约束兜底**——所以抓不住的组合（手没到抓取点、
  接触点太少、夹持力不够、提起后物体没跟手）就是真失败，跟真机一样。
- **能抓什么由手决定，物体是照着这只手定的**：掌长 113mm、四指跨 64mm、指节只能
  探到掌面下约 24mm。物体做成 **5cm 截面 / 9cm 高**：3cm 的方柱太容易倒（夹持力
  超过 0.15N = 重力×半宽÷夹持高度 就会推倒它，实测抓起来已歪 18°、放下去必倒；
  4cm 也倒，5cm 只歪 6° 且站得住），细了手指也夹不到。**间距 18cm**（平抓时张开
  的拇指会向掌侧扫出约 12cm，更密的间距会把旁边的物体扫倒）。抓取几何常数（`A_FINGER=0.105`、`B_PALM=0.060`、`GRASP_UP=0.015`、
  握拳量）是用 `piper_linker_sim/tools/fit_grasp.py` 按"自由握拳时指尖会插进物体
  表面 2~3mm"扫出来的，不是标定出来的。
- **home 位姿与真机一致**：六个关节全 0°（真机 `piper_ctrl_by_sdk.py` 的
  `move_to_home()` = `set_arm_angles([0,0,0,0,0,0])`，角度制），仿真 keyframe
  `home` 就是全零。之前仿真用的是 [0, 90°, -77.3°, 0, 0, 0]，和真机对不上。
- **仿真不需要手眼标定**：真机要从 YOLO 像素反算桌面坐标，所以有 `flat_handeye`
  标定矩阵；仿真里物体位姿是 MuJoCo 真值，没有这一步。

## 运行前提

- 仿真服务在跑（`sim_url`，默认 `http://127.0.0.1:8010`）。部署的 `start.sh` 会自动拉起；
  手动启动：`cd piper_linker_sim && MUJOCO_GL=egl uv run server.py`
- `on_activate` 对仿真服务做健康检查，失败返回 `Err`（不会假装 ACTIVE）。

## 何时使用 / 何时不适用

- 适合：演示、抓放任务编排、仿真↔真机接口语义验证；
- 不支持：移动导航（无底盘）、台面以外的物体、任意放置坐标（只有三个标记区）。

## 与真机包的差异

真机应走 LinkerHand SDK（右手 O6 是 Modbus）+ Piper CAN 驱动（参考 `~/linkerhand-python-sdk`、
`~/piper_177000`），关节名/单位/手势/坐标约定保持一致，便于仿真↔真机切换。差异只在
感知来源（仿真真值 vs 相机 + scene 服务）和执行器参数（仿真里的指关节 kp/力矩上限
是仿真自定值，非官方硬件参数）。

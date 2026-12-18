# Piper + 右 Linker Hand O6 (Modbus) MuJoCo 仿真

模型组成：Piper 标准版（6 自由度臂）+ 灵巧手连接件（Ø39mm 同轴固定板，厚 17.5mm，由 `灵巧手连接件.STEP` 转换）+ 右 Linker Hand O6（11 关节 / 6 独立驱动 / 5 联动）。手基座安装在 link6 法兰前方 17.5mm 处（同轴）。数据溯源与修改记录见 [PROVENANCE.md](PROVENANCE.md)。

场景是一个**工作台式抓放单元**（`scene.xml` 自建，非官方数据）：臂**坐在**一张台面上（台面与臂底座同一
平面 z=0）。台面上分两排：x=0.555 一排是 3 个可抓取任务物体（**5cm 截面 / 9cm 高**，带
freejoint）—— 红色方块 / 绿色长方体（5×5×9cm）、蓝色圆柱（Ø5×9cm），**间距 18cm**；
x=0.40 一排是 3 处纯视觉放置区标记（左/中/右，间距 20cm）。

> ⚠ 尺寸、间距、位置都是照着这只手定的，不是随手取的：
> - **18cm 间距**：平抓姿态下张开的拇指会向掌侧扫出 12cm（拇指尖离物体中心
>   12.1cm + 邻居半宽 2.5cm），15cm 时实测已经擦到旁边那个。两排分开也是同一个原因。
> - **整排 y 从 -0.255 起**：再往 -y 挪，抓取位姿的 IK 残差变大，合指时物体会被
>   推歪 30°，放下去必倒。
> - **5cm 截面**：3cm 的方柱太容易倒 —— 夹持力只要超过 0.15N（= 重力 × 半宽 ÷
>   夹持高度）就会把它推倒，实测抓起来时已经歪 18°，放到台面上必然倒。
> - **9cm 高**：够高才握得住，也保证掌面放平时拇指不会先顶到台面。

另有 `table_cam`（工作区俯视）和 `front_cam`（正面）两台相机。

物体尺寸/间距为什么是这么定的：见
[`../skills/piper_linker/CAPABILITY.md`](../skills/piper_linker/CAPABILITY.md)
的"抓取是怎么实现的"。

## 看仿真的三种方式

```bash
cd piper_linker_sim        # 从仓库根执行

# 1) 原生 MuJoCo 窗口 + HTTP API —— Robonix 驱动和窗口里看到的是同一个实例
DISPLAY=:1 NATIVE_VIEWER=1 PORT=8010 BRIDGE_WS_URL=ws://127.0.0.1:8775 \
  ../.venv/bin/python server.py

# 2) 纯 HTTP 服务 (无头), 浏览器看 WebGL 实时几何；旧 MJPEG 页在 /legacy
MUJOCO_GL=egl PORT=8010 ../.venv/bin/python server.py

# 3) 只看模型, 不带 Robonix 接口 (旧的 main.py)
python main.py
```

`NATIVE_VIEWER=1` 时物理在主线程的窗口循环里步进（GLFW 要求），uvicorn 在后台线程
提供 HTTP API；`MUJOCO_GL` 会自动切成 `glfw`。窗口里拖拽鼠标即可改视角，
跟 `main.py` 的窗口操作一致。

> 注意 1 和 2 是**两种互斥的启动方式**：同时起两个进程会有两份独立仿真，
> Robonix 只会驱动它连的那个（由 `BRIDGE_WS_URL`/端口决定）。

## 通过局域网浏览器访问（Web 版 viewer）

```bash
cd piper_linker_sim        # 从仓库根执行
MUJOCO_GL=egl PORT=8010 uv run server.py
```

服务监听 `0.0.0.0:8010`（8000 被本机其它服务占用），启动时打印可复制的访问地址。
**默认 `/` 是 WebGL 实时三维页面**（`web/index.html` + 随仓库分发的 Three.js r180）：

- 渲染的是编译后 MuJoCo 模型的可视网格几何（`/web/scene.json`，gzip 约 5.2 MB，
  100 个可绘制 geom、479276 个三角形；非 MJPEG、非预录动画、不复用旧截帧）。
- 浏览器每秒 60 次读取紧凑二进制 `/web/state.bin` 的刚体位姿与关节读数（约 4.8 KB/帧，
  见下方布局）；直接来自同一个原生 MuJoCo `model/data`，与技能的物理状态同源。
  同一时刻只允许一个状态请求在途，由独立的定时器控制节奏，不占用渲染回调。
- WebGL 渲染循环按 60 Hz 节拍提交，只取最新一帧状态并合并中间旧帧。HUD 的
  **界面刷新** 统计实际提交的 WebGL 帧数，`同步 xx Hz` 统计完成的二进制状态同步数，
  不再是旧版那样把 HTTP 请求完成次数当成渲染帧率。HUD 显示仿真时间、真实渲染帧率、
  接触数、J1–J6；旧的 `/web/state` JSON 接口保留给脚本兼容。
- 鼠标左键旋转、右键平移、滚轮缩放；预设视角：默认 / 手部近景 / 俯视 / 侧面。
- 旧版 MJPEG 交互页保留在 `/legacy`（可调关节、切换手型/臂姿、查看接触力等），
  仅作兼容与诊断，不作为最终录屏的新前端。

其他设备浏览器打开启动时打印的地址，例如 `http://192.168.1.100:8010`。

## HTTP API

| 端点 | 说明 |
|---|---|
| `GET /state` | 状态快照：qpos/qvel/ctrl/ncon/force/eef + `objects`（桌面物体清单）+ `task` |
| `POST /control` | 写 12 个执行器目标（臂 6 + 手 6） |
| `POST /sim` | `pause` / `play` / `step` / `reset` / `speed` |
| `GET /objects` | 桌面物体清单（名称/颜色/形状/世界坐标/是否在手上）+ 放置区 |
| `GET /cameras`、`GET /camera/{name}/info` | 相机列表；内参 K + 外参（位置/旋转） |
| `GET /camera/{name}/frame.jpg` | 单帧 RGB 快照（JPEG），`?width=&height=&quality=` |
| `POST /manipulation/pick` | `{target}` → `{accepted, run_id, message}`（异步） |
| `POST /manipulation/place` | `{location}` → `{accepted, run_id, message}`（异步） |
| `POST /manipulation/pick_and_place` | `{target, location}`（异步） |
| `GET /manipulation/status` | `?run_id=` → `{known, state, detail}` |
| `POST /manipulation/cancel` | 取消当前任务 |
| `GET /stream.mjpg` | MJPEG 实时流 |
| `GET /web/`、`GET /legacy` | 默认 WebGL 实时视图；旧 MJPEG 交互页 |
| `GET /web/scene.json`、`GET /web/state` | 编译模型的可绘制几何（缓存 gzip）；实时位姿/状态 JSON（脚本兼容） |
| `GET /web/state.bin` | 默认 WebGL 前端使用的紧凑二进制状态帧（约 4.8 KB，`no-store`） |

`/web/state.bin` 为小端序定长头 + 位姿数组，头部 `struct.Struct("<4sIIId6f")` 共 48 字节：

| 偏移 | 类型 | 内容 |
|---:|---|---|
| 0 | 4 字节 | 魔数 `RBS1` |
| 4 | uint32 | `ngeom`（当前 100） |
| 8 | uint32 | `ncon` 接触点数量 |
| 12 | uint32 | 标志位，bit0 表示暂停 |
| 16 | float64 | 仿真时间 `time` |
| 24 | 6 × float32 | 机械臂关节 `arm_rad` |
| 48 | `ngeom` × 12 × float32 | 每个 geom 的 `x,y,z` 与行主序 3×3 旋转矩阵 |

帧长恒为 `48 + ngeom × 48` 字节（当前 4848 字节），替代约 20 KB 的 JSON 位姿数组。

```bash
curl http://127.0.0.1:8010/objects
curl -X POST http://127.0.0.1:8010/manipulation/pick \
  -H 'Content-Type: application/json' -d '{"target":"红色方块"}'
curl "http://127.0.0.1:8010/manipulation/status?run_id=<id>"
curl -o /tmp/table.jpg http://127.0.0.1:8010/camera/table_cam/frame.jpg
```

设置全部 12 个执行器目标值：

```bash
curl -X POST http://127.0.0.1:8010/control \
  -H 'Content-Type: application/json' \
  -d '{"ctrl":[0,1.57,-1.3485,0,0,0,0,0,0,0,0,0]}'
```

其中前 6 个是 Piper 执行器，后 6 个是 Linker Hand 的独立手指执行器（拇指旋转、拇指弯曲、食指/中指/无名指/小指弯曲，0=张开，1.6=最大弯曲；DIP/IP 关节按 0.89/1.86 比例联动）。

## 抓取/放置

`manipulation.py` 在仿真进程内实现整套抓放：臂 6 关节逆解（阻尼最小二乘 + 线搜索 +
随机重启，耗时求解在后台线程异步执行）、抓取姿态求解、任务状态机、失败判定。
目标关节轨迹由 `ArmTrajectory` 统一生成：单段五次多项式、多路点夹持三次样条，
复合五次时间缩放，起停速度/加速度为零、内部路点连续；终点等待物理关节满足
`tol=0.035 rad`、`vtol=0.03 rad/s` 后才进入下一步。`MoveArm`、`GoHome` 和
笛卡尔对位都走这条 C2 轨迹；旧恒速 `slew_arm` 分支已删除，不再在每段用速度方波
突然启停。抓取融合“接近高位→低位”一条连续弧线，放置融合“转移高位→下放低位”
一条连续弧线，低位掌心对准/合手/触觉判定和落点验收不降级。
抓取序列与真机 `catch_with_linker_hand_flat.py` 的 direct_down 一致（原平抓朝向 →
张手 → 抓取点上方 → 垂直下降 → 掌心闭环对准 → 握拳 → 触觉判定 → 原姿态抬起），
**抓持是手指真实接触力压出来的摩擦夹持**，没有吸附/约束兜底；抓不住就是失败。
细节（为什么不用雅可比伺服、抓取姿态怎么定的、失败判据）见
[`../skills/piper_linker/CAPABILITY.md`](../skills/piper_linker/CAPABILITY.md)。

回归检查（改场景布局或抓取常数后应重跑）：

```bash
../.venv/bin/python tools/reliability_audit.py    # 可靠性审计 (见下)
../.venv/bin/python tools/pick_place_matrix.py    # 3 物体 × 3 放置区
../.venv/bin/python tools/test_manip.py "pick:红色方块" "place:右侧"
../.venv/bin/python tools/ik_reachability.py       # 新布局的可达性 (改场景后先跑它)
../.venv/bin/python tools/fit_grasp.py             # 重扫抓取几何常数 A/B
../.venv/bin/python tools/snap_grasp.py 任务物体名  # 给抓取姿态拍四视图
```

> 注：`fit_grasp.py` / `fit_object.py` 是**几何**筛选（自由握拳时手指会插进物体
> 多少），最后一定要用 `reliability_audit.py` 的物理结果复核 —— 几何上"刚好"的
> 位置，物理上未必夹得住。

## 连续轨迹实测（2026-12-18）

隔离仿真同一脚本、同一单 worker、红色方块→右侧，取前/后各一次干净记录；平滑度
按实际关节轨迹的一阶/二阶差分统计。`006b5c1` 为旧的分段限速版，当前版为 C2
连续轨迹版（仅改 `manipulation.py`，抓取/放置验收阈值不变）。

| 指标 | `006b5c1` 旧运动 | 连续轨迹版 | 变化 |
|---|---:|---:|---:|
| 任务结果 | SUCCEEDED | SUCCEEDED | — |
| 仿真耗时 | 63.62 s | 58.86 s | -7.5% |
| 隔离运行 wall-clock | 10.76 s | 10.56 s | -1.9% |
| 最大关节加速度（控制周期差分） | 125.45 rad/s² | 24.75 rad/s² | **-80.3%** |
| 关节加速度 RMS | 6.604 rad/s² | 1.793 rad/s² | **-72.8%** |
| 明显启停次数（速度方向/停顿事件） | 12 | 6 | **-50%** |
| 落点 XY 误差（上限 30 mm） | 12.84 mm | 13.91 mm | 仍约 1.4 cm |

另做 7 种“3 种任务物体 × 可用放置区”×2 次可靠性回归，14/14 `SUCCEEDED`，最大
落点误差 23.6 mm。并发矩阵的时间会受 CPU 竞争影响，不用于上表提速结论。

**真实 Robonix 全栈复测**（`rbnx boot` + 原生 MuJoCo + bridge + 官方 client，2026-12-18）：
同一会话文字输入①`抓取红色方块`，等自然语言“已抓起…完成”后再输入②`放到右边`。

| 阶段 | 发送→物理成功（含 Pilot 接单） | executor 计划时长 | 结果 |
|---|---:|---:|---|
| 抓红色方块 | 36.79 s | 33.08 s | `a86517d8` SUCCEEDED，红 `[0.1517,-0.0049,0.1279]`，`grasped=true` |
| 放到右边 | 31.15 s | 29.00 s | `5a25c425` SUCCEEDED，红 `[0.4005,-0.1911,0.0449]`，`grasped=false` |

落点目标 `[0.40,-0.20]`，平面误差 8.9 mm，台面支撑正常；绿色、蓝色全程未移动。
官方 client 两轮最终自然语言回复都到达（分别晚于物理成功 2.55 s / 6.61 s）。
与前版异步提速提交 `006b5c1` 的全栈实录（32.0 s +22.6 s）相比，本次更平顺但更慢：
真实文字任务物理耗时合计约 67.9 s，比旧版约 54.6 s 多 13.3 s。这是用平滑加减速
换稳定性的取舍；若只追求最快 wall-clock，应回到前版或继续调速度上限，而不是把
两次不同负载的单次录像当成严格基准。

## 帧率 / 录制不掉帧（历史问题记录）

最早逆解（阻尼最小二乘 + 多初值扫描）是在物理循环里同步跑的：难解的目标（台面外侧、
抓取位姿附近）会把整张初值表跑穿，**单次最长 4.2 秒** —— 表现就是窗口一顿、MJPEG
和录制大面积掉帧。

此后先给逆解加了额度并做成"分帧续解"，现已进一步改到后台线程：`Kinematics.ROUND_BUDGET_S` 限住一轮
`update()` 里所有逆解的总时长，`SEED_BUDGET_S` 限住单个初值；预算内没解好，
这一帧就不推进这个航点，**下一帧从上次断的初值接着扫**（游标 `last_seed_index`），
所以精度不掉，只是这一步动作晚几十毫秒开始。真扫完整张表还是不可达时会"升档"
（临时抬高预算重扫一遍），避免因为截断误判不可达。

当时（9 个抓放任务、25214 帧）的实测，保留作历史：

| | 改之前 | 改之后 |
|---|---|---|
| 单帧最长 | **4212 ms** | **30.8 ms** |
| 帧耗时 p99 | — | 12.7 ms |
| 帧耗时中位 | 0.9 ms | 0.78 ms |
| >16ms（60fps 掉帧） | 0.8% | **0.01%**（3 帧） |
| >33ms（30fps 掉帧） | 有 | **0** |

渲染本身不是瓶颈（1280×720 EGL 5.5ms/帧，180fps 上限）。

### WebGL 前端刷新率审计（2026-12-18）

旧 WebGL HUD 把“每秒完成的 `/web/state` JSON 请求数”标成“界面刷新”，而且轮询挂在
`requestAnimationFrame` 上。真实全栈录屏时该数字会掉到个位数；它既不是实际的 WebGL
提交帧率，也不能证明画面跟得上状态。现在两者分开计量并分别优化：

- 渲染：单一 `setAnimationLoop`，按 60 Hz 节拍预算提交；HUD 统计实际调用
  `renderer.render()` 的次数。
- 状态：`/web/state.bin` 二进制 float32 帧（4.8 KB，去掉了约 20 KB JSON 的序列化、
  `JSON.parse` 与逐元素四舍五入）；一个请求在途，完成后的 `setTimeout` 排下一次，
  不再被渲染帧回调拖住；渲染循环只消费最新状态，旧帧可丢弃但不会阻塞。

本机硬件加速 Microsoft Edge（ANGLE + RTX 5070 Laptop GPU，headless，但启用真实 GPU）
对 1920×1040 画面的实测；录屏负载是 Playwright `recordVideo`：

| 场景 | WebGL 实际渲染 | 状态同步完成 | 最新状态应用到画面 | HUD 界面刷新 |
|---|---:|---:|---:|---|
| 新版，单页全尺寸录屏 12 s | 59.49 fps 平均，最低窗口 58.53 | 45.65 Hz 平均（窗口 20–59） | 41.20 Hz 平均，最低窗口 16 | 59–60 fps |
| 新版，官方 Client + WebGL 同屏 1920×1040 录屏 12 s | **59.63 fps 平均，最低窗口 58.70** | **54.66 Hz 平均** | **50.80 Hz 平均** | **59–60 fps** |
| 新版，960×520 录屏时真实执行 `pick(红色方块)` 15 s | 59.39 fps 平均，最低窗口 57.92 | 42.44 Hz 平均（窗口 11.8–61.1） | 38.23 Hz 平均 | 58–60 fps |
| 新版，不录屏 1440×900，仅测 WebGL 单页 10 s | 59.26 fps 平均 | 57.20 Hz 平均 | 53.86 Hz 平均 | 59–60 fps |

同屏录屏时状态请求的平均每窗口往返约 10.05 ms；抓取运动时单次请求尾部延迟增大，
状态同步窗口均值约 42 Hz、单窗口最低约 12 Hz；相机/编码等负载也会让同步率波动。
这些是数据同步的实测值，WebGL 实际提交帧率仍保持在约 59 fps；这正是 HUD 上
“同步 xx Hz”与“界面刷新 fps”分开显示的原因。旧版在同一同屏录屏布局的
10 s 对照中 HUD 在 28–72 之间大幅波动（平均值约 52.6，但真实先前全栈实录中曾多次
落到 4–20），而且该旧数字只是 JSON 轮询完成率，不是渲染帧率。以上均为实际计数，
不是 CSS/补间动画或硬编码 FPS。

## 可靠性审计

`tools/reliability_audit.py` 跑完整抓放矩阵，逐帧量化三类问题并给阈值判定：

| 指标 | 怎么量 | 实测 |
|---|---|---|
| **穿模** | 手部网格顶点压进物体体内的最深穿透（几何判定，逐网格顶点） | **1.0~1.6mm**（峰值出现在合指瞬间，稳定夹持后约 1mm） |
| **颤抖** | ① 相邻控制周期的指令跳变 ② "该静止"时的关节速度 ③ 该静止时速度反复换向的次数 | 0.012 / 中位 0.02、偶发 0.13 / 0~1 次 |
| **浮空取物** | 建立抓持时手部网格到物体表面的实际间隙（负值=压进去）；物体未被抓却离台面 >6cm 的帧数 | -1~+1mm / 0 |
| 臂穿台 | 机械臂碰撞体压进台面的深度 | 0~0.5mm |
| 抓持接触 | 建立抓持时手-物接触点个数 | 3~17 |
| 落点 | 与放置区中心的水平误差 | **1.1~2.1cm**（闭环对位后的残差） |
| 放置后姿态 | 物体是否还站着（倾角 <15°） | **9/9 都站着**（0.0°） |

阈值：穿模深度 >2mm、指令跳变 >0.02rad、qvel 跳变 >0.5、抖动计数 >4、掌腔偏差
>3mm、臂穿台 >3mm 判为不合格。退出码非 0 表示有指标超阈。

> 关于穿模阈值：现在指尖夹持力约 2.5N，接触是 MuJoCo 的软弹簧（刚度按
> m_eff/timeconst² 走），指尖网格本来就有一个 ~1mm 量级的"压进去"——真机对应的是
> 橡胶指腹被压扁。所以判据是**深度 >2mm**（那就不是指腹变形、而是刚性指节插进
> 物体了），顶点个数只作参考：同样 1mm，切向擦过带出几千个顶点、正着压只有几百个。

> `0.0.0.0` 只用于服务端监听；客户端必须使用服务器实际 IP。公网部署前请增加认证、HTTPS 和控制权限校验。

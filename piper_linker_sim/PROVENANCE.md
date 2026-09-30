# Piper + Linker Hand O6 数据溯源与修改清单

生成日期：2026-09-10（2026-09-17 手部由左手换装为右手，见第七节）
审计方式：网格逐字节校验和对比、MJCF 与官方 URDF 数值级比对（运动学 11 连杆 × 10 随机位姿最大偏差 1.2e-6、惯量全匹配、关节轴全一致；右手于 2026-09-17 按同一方法复检，偏差 ≤6e-9）。

源项目：

- **A** = `agx_arm_sim/`（Piper 官方仿真，来源 AgileX）
- **B** = `linkerhand-urdf/`（Linker Hand 官方 URDF，来源灵心巧手；右手取 `O6/right/`）
- **C** = `灵巧手连接件.STEP`（仓库根目录，用户提供，臂-手连接件 CAD）

---

## 一、文件级清单

| 本项目文件 | 来源 | 状态 |
|---|---|---|
| `piper/piper.xml` | A: `mujoco/agilex_arm/agilex_piper/piper.xml` | **修改**（见第二节） |
| `piper/assets/`（84 个网格） | A: `mujoco/agilex_arm/agilex_piper/assets/` | **未改**，字节级一致 |
| `piper/` 根目录的 84 个网格 | 同上 | 未改，但是**冗余副本**（路径调试产生） |
| `assets/piper/`（84 个网格） | 同上 | 未改，冗余副本，**未被引用可删** |
| `linkerhand_o6_right/meshes/`（12 个 STL） | B: `O6/right/meshes/` | **未改**，字节级一致 |
| `linkerhand_o6_right/linkerhand_o6_right.xml` | B: `O6/right/linkerhand_o6_right.urdf` 转换生成 | 数值全部来自 URDF（转换工具产出，已验证） |
| `piper/piper.xml` 内嵌的手指树 | 同上 | 数值全部来自 URDF（见第三节） |
| `scene.xml` | 自建 | 场景组合文件（地板/灯光/执行器/联动约束） |
| `tools/urdf_to_mjcf.py` | 自建 | URDF→MJCF 转换器 |
| `server.py` / `main.py` / `README.md` | 自建 | Web viewer 与本机启动脚本 |

---

## 二、`piper/piper.xml` 相对官方原版的修改

### 改了

| 项 | 原版 | 修改后 | 原因 |
|---|---|---|---|
| `<compiler meshdir>` | `assets` | `.` | 目录布局 |
| 聚光灯 `target` | `link8` | `rh_hand_base_link` | link8 已删除 |
| link7/link8 两指夹爪（含 joint7/8、碰撞盒） | 存在 | **删除** | 换装灵巧手 |
| joint8=−joint7 联动等式 | 存在 | 删除 | 随夹爪移除 |
| `gripper` 执行器 | 存在 | 删除 | 随夹爪移除 |
| keyframe `home` | qpos 8 值 / ctrl 7 值 | 6 值 / 6 值（保留的前 6 个数值不变） | 去掉两个手指关节 |
| link6 碰撞体 | `mesh="link6"`（未裁剪整块网格，MuJoCo 自拟合出胶囊） | `mesh="link6_trimmed" type="mesh"`（2026-09-17） | 自拟合胶囊圆心落在工具轴 +33mm 的凸台处（真机该凸台已被灵巧手替换），伸进手部安装空间，张开位就顶住拇指 11.8mm 且 kp=2 的伺服推不动 |
| 在 link6 下新增 | — | O6 手指树（12 个 body，见下节） | 本次任务本体 |

### 没改

- 臂部 6 个关节的**全部参数**：位置/四元数/惯量/关节轴/限位/执行器增益（kp=80/80/80/40/10/10, kv=5/5/5/5/1.5/1.5）
- 全部材质定义（gray_mat、red_mat 等 9 种颜色）
- 全部 84 个网格引用
- `default` 类、`option`（integrator/cone/impratio）、`contact` 排除项
- base_link→link1→…→link6 的整棵运动树

---

## 三、手指树数据来源（`piper/piper.xml` 内嵌部分）

### 完全来自 B: `O6/right/linkerhand_o6_right.urdf`

| 数据 | 验证 |
|---|---|
| 碰撞几何 | 手部 12 个碰撞体 = URDF 碰撞网格（type="mesh"）。注意：需显式声明 `type="mesh"`，否则会继承 Piper 默认 class 的 `type="capsule"` 退化为胶囊代理（2026-09-10 修复，此前拇指两节的胶囊体曾显示为两个"菱形"） |
|---|---|
| 12 个 body 的 pos/quat | 与 URDF 数值级一致（偏差 ≤1.2e-6，文本舍入级；右手复检 ≤6e-9） |
| 12 个 body 的质量/质心/惯量张量 | 特征值分解后全匹配（拇指树曾遗漏 11 个，2026-09-10 已回填修复） |
| 11 个关节的轴、驱动关节限位 | 全一致（thumb_cmc_yaw 0–1.36、thumb_cmc_pitch 0–0.58、四指 MCP 0–1.6） |
| mimic 联动比 | 1.86（拇指 IP）、0.89（四指 DIP），与 URDF `<mimic multiplier>` 相同 |
| 材质颜色 | hand_silver=0.5 0.5 0.52、hand_black=0.15 0.15 0.15，来自 URDF `<material>` |
| 手基座安装位 | link6 + 工具轴×17.5mm（同轴，经连接件安装），依据 C 的 CAD 几何；link6 外观已裁剪至法兰面（`link6_trimmed.stl`，前伸凸台真机已被灵巧手替换） |
| `piper/adapter.stl` | C: `灵巧手连接件.STEP` 经 gmsh 网格化 + 坐标变换（mm→m、CAD 装配系→link6 法兰系） | 由 CAD 生成，非手工建模 |
| link6 视觉/碰撞网格 | 官方 `link6.stl` 含法兰前 40mm 凸台（真机已被灵巧手替换）。已生成 `link6_trimmed.stl`（裁至法兰面 + 封盖圆盘）。外观自始用裁剪版；碰撞原先仍用整块网格（MuJoCo 自拟合胶囊），2026-09-17 改为裁剪网格 `type="mesh"`，见第二节。两处原行注释均保留可一键切回 |

### 有意的设计差异（与 URDF 字面不同，已声明）

| 项 | URDF 原值 | 本项目 | 原因 |
|---|---|---|---|
| mimic 子关节限位（dip/ip） | 1.43 / 1.08 | 1.424 / 1.0788（=联动比×驱动范围） | MuJoCo 等式约束需子关节能跟满驱动范围；URDF 的 1.08 与自身 mimic 比 1.86×0.58=1.0788 矛盾 |
| mimic 实现方式 | `<mimic>` 标签 | `<equality><joint polycoef>` | MuJoCo 不支持 URDF mimic |

### 两个源项目都没有、为仿真稳定自定的参数

| 参数 | 值 | 说明 |
|---|---|---|
| 手部执行器增益 | kp=20, kv=0.2, forcerange **±0.1**（关节力矩 Nm） | URDF 仅有 effort=100。kp=30 会发散；kp=2 时手指被物体挡住压不出法向力（提不起来）。forcerange 是**关节力矩**不是指尖力：0.1Nm ÷ 4cm 力臂 ≈ 2.5N 指尖力，正好捏住 60g 物体；给 ±2~±10（原来写错成"±2N"）相当于指尖 50~200N，会把物体压进掌心，实测穿模 10mm |
| 手部关节动力学 | frictionloss 0.005 / armature 0.005 / damping 0.02（`<default class="hand">`，由 `rh_hand_base_link` 的 childclass 引入） | 原来手部关节**继承了臂的 `class="piper"`**（frictionloss=0.3Nm、armature=0.005）。0.3Nm 的指关节摩擦是致命量级——指关节本身力矩只有 0.1Nm，摩擦力一吃手指根本合不拢（实测 ±0.5N 力限下手指纹丝不动）。指关节按真实量级重设：摩擦 5mNm、折算惯量 5g·cm² |
| 等式约束 solref | 0.02 1 | 接近 MuJoCo 默认的软约束参数 |
| 独立手模型关节阻尼 | damping 0.05 / frictionloss 0.15 / armature 0.001 | 仅 `linkerhand_o6_right.xml`，场景嵌入树未使用 |

---

## 四、`scene.xml`（自建，无对应源文件）

来自 A 的：`<include file="piper/piper.xml">` 整体。
来自 B 的：12 个手网格路径、2 个材质定义（数值同 URDF）。
自建的：地板、灯光、`timestep=0.001`、link6↔手基座接触排除、6 个手部执行器、5 个 mimic 等式。

---

## 五、网页/脚本（`server.py`、`main.py`、`tools/`）

全部为本次开发自建，不含任何源项目数据。
其中手势预设（握拳/比耶/OK 等）与臂姿态预设的关节值为经验设定，非硬件标定数据。

---

## 六、已知遗留

- Piper 网格存在三份拷贝（`piper/assets/`、`piper/` 根、`assets/piper/`），当前仅前两份被引用，可清理 `assets/` 目录及 `piper/` 根副本其一。
- `.render/` 为调试期渲染临时目录，可删。

---

## 七、2026-09-17 换装右手（相对左手版本的改动）

原模型为左 Linker Hand O6，现整体换为右手。改动范围与依据：

| 改动 | 左手版本 | 右手版本 | 依据 |
|---|---|---|---|
| 网格 | `linkerhand_o6_left/meshes/`（12 STL） | `linkerhand_o6_right/meshes/`（12 STL，**与 B 的 `O6/right/meshes/` 字节级一致**） | B；左右网格逐字节不同，非镜像复用 |
| 独立手模型 | `linkerhand_o6_left.xml` | `linkerhand_o6_right.xml` | 由 `tools/urdf_to_mjcf.py` 从右手 URDF 生成 |
| 模型名 | `piper_linkerhand_o6_left` | `piper_linkerhand_o6_right` | 同上 |
| 关节/body/网格名 | `lh_*` | `rh_*` | 与右手 URDF 命名一致 |
| 拇指旋转（cmc_yaw） | 轴 `0 0 1`、限位 0–1.3 | 轴 `0 0 -1`、限位 0–**1.36** | 右手 URDF 本身即镜像（含限位差异） |
| 拇指 IP 联动比 | 2.29 | **1.86** | 右手 URDF `<mimic multiplier>` |
| 手部其余数值 | — | 全部按右手 URDF 更新（pos/quat/惯量/质量） | 镜像后数值不同，逐项取自 URDF 而非取反 |
| 手臂运动学、连接件、安装位 | — | **未动**：手基座仍为 link6 工具轴 +17.5mm（`pos="0 0 0.0175"`，单位四元数） | 连接件两面同心且 4×M3 孔对称，左右手安装面相同；手基座系 +z 指向手掌，左右手一致 |
| link6 碰撞体 | 整块 `link6.stl` 自拟合胶囊 | 裁剪网格 `type="mesh"` | 与换手无关的既有问题（左右手穿透量相同：−15.30 vs −15.29 mm），一并修复 |

右手复检结果（同一套校验方法）：FK 最大偏差 2.5e-10 m / 6.0e-9（旋转矩阵元），惯量 4.8e-13，质量 3.9e-10，质心 4.7e-10，关节轴 0，限位与联动比全一致；home 位姿下仿真 2 s 无发散。

**仿真侧受影响的接口**（本次一并跟进）：`scene.xml` 网格路径与等式、`server.py` 手基座 body 名与 `/xml` 白名单、`bridge_client.py` 末端 body 名与 hello 报文 `robot` 字段、`README.md`。

**部署栈同步**：`../piper_linker_deploy/`（Robonix 部署栈）已同步换为右手——`urdf/make_urdf.py`（改为 `--side` 可选，默认右手）与重新生成的 `urdf/piper_linker_o6_right.urdf`、ROS skill 关节名表（`skills/piper_linker/piper_linker/main.py`，拇指偏航限位同步 1.3→1.36）、`soma.yaml` 的 `urdf.path`/`model_name`/`urdf_link`、`ros/run_bridge.sh` 的 URDF 路径与 /tf 说明、`robonix_manifest.yaml` 与各 CAPABILITY/manifest 描述、`SetJoint.srv` 注释、部署 `README.md` 的关节映射表。旧 `piper_linker_o6_left.urdf` 已删（`python3 urdf/make_urdf.py --side left` 可复现，已验证与删前逐字节一致）。`rbnx-build/` 生成代码不含手部名，无需重新 codegen。

三层名称一致性已交叉校验：MJCF 17 关节 = 部署 URDF 17 个可动关节（同名），skill 的 12 项 `JOINTS` 表下标与限位逐项对齐仿真执行器。

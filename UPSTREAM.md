# 上游来源与许可（UPSTREAM）

本仓库分发的模型数据来自以下上游项目。逐文件的溯源与修改清单见
[`piper_linker_sim/PROVENANCE.md`](piper_linker_sim/PROVENANCE.md)；
本文件记录**可复现的上游坐标（commit）、许可、以及本仓库实际分发了哪些文件**。

本项目自身代码以 **MulanPSL-2.0** 分发，见 [`LICENSE`](LICENSE)。

---

## 1. AgileX Piper 机械臂

| 项 | 值 |
|---|---|
| 上游 | https://github.com/agilexrobotics/agx_arm_sim |
| commit | `f8cd8b147c75d59e14f90fb0646770eefa268ed0`（2026-07-29，"update mujoco model"） |
| 许可 | **MIT** — 上游 `README.md` §License 声明；上游仓库**没有 LICENSE 文件**（已用 GitHub API 核对该 commit 的根目录） |

本仓库分发的文件：

| 文件 | 说明 |
|---|---|
| `piper_linker_sim/piper/*.stl` `*.obj`（84 个网格） | **未修改，逐字节一致** — 84/84 通过 `cmp` 对比上游 `agx_arm_sim/mujoco/agilex_arm/agilex_piper/assets/` |
| `piper_linker_sim/piper/piper.xml` | **修改版** — 与上游相差 173 行：移除 link7/link8 两指夹爪（含 joint7/8 与驱动）并换装 LinkerHand O6、link6 碰撞网格换成 `link6_trimmed.stl`、keyframe `home` 由 8 维裁到 6 维、聚光灯 target 由 `link8` 改为 `rh_hand_base_link` |

许可文本：[`LICENSES/AgileX-MIT.txt`](LICENSES/AgileX-MIT.txt)

> ⚠️ **署名待确认**：上游只写了 "MIT License" 而没有版权署名行。`LICENSES/AgileX-MIT.txt`
> 中的版权行取自 AgileX 同厂商仓库
> [`agilexrobotics/piper_sdk`](https://github.com/agilexrobotics/piper_sdk) 的 LICENSE
> （`Copyright (c) 2024 Agilex Robotice Co., Ltd.`）。如需权威署名请向 AgileX 确认。

## 2. 灵心巧手 LinkerHand O6（右手）

| 项 | 值 |
|---|---|
| 上游 | https://github.com/linker-bot/linkerhand-urdf |
| commit | `075cc7d42cc1e756bdcbece0fc069a0779fc5237`（2026-08-06，"Rename O30i directory to O30"） |
| 许可 | **Apache-2.0** — 上游带 LICENSE 文件 |

本仓库分发的文件：

| 文件 | 说明 |
|---|---|
| `piper_linker_sim/linkerhand_o6_right/meshes/*.STL`（12 个） | **未修改，逐字节一致** — 12/12 通过 `cmp` 对比上游 `O6/right/meshes/` |
| `piper_linker_sim/linkerhand_o6_right/linkerhand_o6_right.xml` | 由上游 `O6/right/linkerhand_o6_right.urdf` **转换生成**（本项目工具产出，数值全部取自 URDF） |

许可文本：[`LICENSES/LinkerHand-Apache-2.0.txt`](LICENSES/LinkerHand-Apache-2.0.txt)

## 3. 臂-手连接件（CAD）

`灵巧手连接件.STEP`（仓库根目录，由项目方提供）→ 转换为
`piper_linker_sim/piper/adapter.stl`，即 MJCF 中 `piper_linker_sim/piper/piper.xml`
引用的 `adapter.stl`。版权归提供者，随本项目许可证一并分发。

## 4. MuJoCo

`mujoco>=3.12.0` 作为 pip 依赖使用（见 `pyproject.toml` 与 `uv.lock`）。
**本仓库不分发任何 MuJoCo 源码**；MuJoCo 本身采用 Apache-2.0。

## 5. 未随本仓库分发的目录

以下内容被 `.gitignore` 排除，仅存在于本地工作目录，**不属于本仓库的分发内容**：

| 目录 / 文件 | 原因 |
|---|---|
| `agx_arm_sim/` | 上游 git clone。模型实际引用的网格已复制进 `piper_linker_sim/piper/`，运行时不需要 |
| `linkerhand-urdf/` | 上游 git clone。手部网格已复制进 `piper_linker_sim/linkerhand_o6_right/meshes/` |
| `piper_linker_sim.bak/` | 2026-09-17 的过期整目录快照 |
| `piper_linker_sim/assets/`、`piper_linker_sim/piper/assets/` | 各 84 个网格的冗余副本，**未被任何 MJCF 引用**（`piper_linker_sim/PROVENANCE.md` 第一节已标注可删） |
| `piper_linker_deploy/reference/` | 第三方参考包副本；其上游许可证与归属尚未落实，故不随本仓库分发 |
| `media/`、`demo.mp4`、`*.mp4` | 未被任何文档引用的演示素材 |

## 6. 重新生成 URDF（可选）

`piper_linker_deploy/urdf/make_urdf.py` 依赖上游 URDF 才能重跑，需按上表 commit
取回 `agx_arm_sim` 与 `linkerhand-urdf`。仓库内已包含生成结果
`piper_linker_deploy/urdf/piper_linker_o6_right.urdf`，**正常使用无需重新生成**。

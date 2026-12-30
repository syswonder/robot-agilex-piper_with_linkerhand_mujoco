#!/usr/bin/env python3
"""生成 Piper + LinkerHand O6 合并 URDF (默认右手, --side left 可出左手).

拼接方式与 piper_linker_sim/piper/piper.xml 中的 MJCF 一致 (PROVENANCE.md):
  1. 取 Piper 官方 URDF, 删除夹爪 (joint6_to_gripper_base/joint7/joint8,
     gripper_base/link7/link8) — 对应 MJCF 中夹爪同样被移除;
  2. 取 LinkerHand O6 对应侧 URDF, 整棵挂到 link6 下;
  3. 固定关节 <prefix>_adapter_joint, origin z=+0.0175m (连接件同轴 17.5mm),
     与 MJCF 中 <body name="rh_hand_base_link" pos="0 0 0.0175"> 相同;
  4. mesh 路径统一为 package:// 形式:
     - piper_description       → piper_linker_sim/piper/ (assets/ 下)
     - linkerhand_o6_<side>    → linkerhand-urdf/O6/<side>/

注意: 当前仿真本体 (piper_linker_sim/) 装的是右手, 部署用右手 URDF.

用法: python3 make_urdf.py [--side right|left]
"""
from __future__ import annotations

import argparse
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent                            # 仓库根

PIPER_URDF = Path(os.environ.get("PIPER_URDF",
                                "/home/czn/my_arm_deploy/urdf/piper.urdf"))  # 外部输入, 可用 env 覆盖

SIDES = {
    "right": dict(prefix="rh", hand=REPO / "linkerhand-urdf/O6/right/linkerhand_o6_right.urdf"),
    "left":  dict(prefix="lh", hand=REPO / "linkerhand-urdf/O6/left/linkerhand_o6_left.urdf"),
}
HAND_OFFSET_Z = 0.0175                        # m, 同 MJCF 手基座 pos

DROP_JOINTS = {"joint6_to_gripper_base", "joint7", "joint8"}
DROP_LINKS = {"gripper_base", "link7", "link8"}


def indent(elem: ET.Element, level: int = 0) -> None:
    """缩进美化 (ElementTree 没有 pretty print 的旧版本兼容实现)."""
    pad = "\n  " * level
    if len(elem):
        if not (elem.text or "").strip():
            elem.text = pad + "  "
        for child in elem:
            indent(child, level + 1)
        if not (child.tail or "").strip():
            child.tail = pad
    if level and not (elem.tail or "").strip():
        elem.tail = pad


def main(side: str = "right") -> int:
    prefix = SIDES[side]["prefix"]
    hand_urdf = SIDES[side]["hand"]
    adapter_joint = f"{prefix}_adapter_joint"
    hand_base = f"{prefix}_hand_base_link"
    out = HERE / f"piper_linker_o6_{side}.urdf"

    piper = ET.parse(PIPER_URDF).getroot()
    hand = ET.parse(hand_urdf).getroot()

    # 1. 去掉 Piper 夹爪
    for j in list(piper.findall("joint")):
        if j.get("name") in DROP_JOINTS:
            piper.remove(j)
    for l in list(piper.findall("link")):
        if l.get("name") in DROP_LINKS:
            piper.remove(l)

    # 2. 手部 links + joints + 顶层 materials 并入
    for mat in hand.findall("material"):
        piper.append(mat)
    for link in hand.findall("link"):
        # mesh 相对路径 → package:// 统一形式
        for mesh in link.iter("mesh"):
            fn = mesh.get("filename", "")
            if not fn.startswith("package://"):
                mesh.set("filename", f"package://linkerhand_o6_{side}/{fn}")
        piper.append(link)
    for joint in hand.findall("joint"):
        piper.append(joint)

    # 3. 连接件固定关节: link6 -> <prefix>_hand_base_link, z+17.5mm, 无旋转
    adapter = ET.Element("joint", {"name": adapter_joint, "type": "fixed"})
    ET.SubElement(adapter, "origin",
                  {"xyz": f"0 0 {HAND_OFFSET_Z}", "rpy": "0 0 0"})
    ET.SubElement(adapter, "parent", {"link": "link6"})
    ET.SubElement(adapter, "child", {"link": hand_base})
    piper.append(adapter)

    # KDL 不支持根 link 带 <inertial>，会在 robot_state_publisher 启动时
    # 报 "root link base_link has an inertia specified" 告警。加一个无质量
    # 的固定根链接，把原 base_link（含原惯量、几何和全部关节引用）原样
    # 挂在下面；所有原有 link 名与 TF 变换保持不变。
    dummy_root = "base_link_dummy"
    dummy_joint = f"{dummy_root}_joint"
    piper.insert(0, ET.Element("link", {"name": dummy_root}))
    anchor = ET.SubElement(piper, "joint", {"name": dummy_joint, "type": "fixed"})
    ET.SubElement(anchor, "parent", {"link": dummy_root})
    ET.SubElement(anchor, "child", {"link": "base_link"})

    piper.set("name", f"piper_linkerhand_o6_{side}")
    indent(piper)
    ET.ElementTree(piper).write(out, encoding="utf-8", xml_declaration=True)

    # 4. 自检: 树连通、无孤儿 link、关节名与 MJCF 对齐
    root = ET.parse(out).getroot()
    links = {l.get("name") for l in root.findall("link")}
    joints = root.findall("joint")
    children = set()
    names = [j.get("name") for j in joints]
    assert len(names) == len(set(names)), "duplicate joint names"
    for j in joints:
        child = j.find("child").get("link")
        assert child not in children, f"{child} has two parents"
        children.add(child)
    roots = links - children
    assert roots == {dummy_root}, f"unexpected roots: {roots}"
    expect_joints = {"base_link_dummy_joint"} | {f"joint{i}" for i in range(1, 7)} | {
        f"{prefix}_thumb_cmc_yaw", f"{prefix}_thumb_cmc_pitch", f"{prefix}_thumb_ip",
        f"{prefix}_index_mcp_pitch", f"{prefix}_index_dip", f"{prefix}_middle_mcp_pitch",
        f"{prefix}_middle_dip", f"{prefix}_ring_mcp_pitch", f"{prefix}_ring_dip",
        f"{prefix}_pinky_mcp_pitch", f"{prefix}_pinky_dip", adapter_joint}
    assert set(names) == expect_joints, f"joint mismatch: {set(names) ^ expect_joints}"
    print(f"[make_urdf] {side}: {len(links)} links, {len(joints)} joints -> {out}")
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", choices=sorted(SIDES), default="right",
                    help="手部侧别 (默认 right, 与当前仿真本体一致)")
    sys.exit(main(ap.parse_args().side))

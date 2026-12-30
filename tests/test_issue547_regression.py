#!/usr/bin/env python3
"""robonix#547 回归测试（无需启动 ROS/Docker）。

覆盖:
  1. bridge_client 把 Manipulator.scene_objects() 的真实物体状态写入 state 帧,
     而不是空列表；机器人关节仍只包含 17 个铰接关节。
  2. URDF 有无质量的固定根 base_link_dummy, 原 base_link 的惯量保持不变,
     因而 KDL 不再把带惯量的 base_link 当根链接。
  3. Docker 启动脚本带有 IPC/UID/HOME 预检与正确启动参数。

运行: .venv/bin/python -m unittest tests.test_issue547_regression -v
真机 ROS 跨容器与实时性验证见测试报告 docs/issue547_regression_20261230.md。
"""
from __future__ import annotations

import os
import sys
import threading
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "piper_linker_sim"


class Issue547Regression(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        os.chdir(SIM)
        sys.path.insert(0, str(SIM))
        import bridge_client
        import manipulation
        import mujoco

        cls.bridge_client = bridge_client
        cls.model = mujoco.MjModel.from_xml_path("scene.xml")
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_forward(cls.model, cls.data)
        cls.lock = threading.Lock()
        cls.manipulator = manipulation.Manipulator(cls.model, cls.data, cls.lock)

    def test_bridge_state_carries_real_task_objects(self) -> None:
        client = self.bridge_client.BridgeClient(
            self.model, self.data, self.lock, lambda: None,
            "ws://unused", objects_fn=self.manipulator.scene_objects,
        )
        state = client.build_state()
        arm = state["robot"]["arm"]
        objects = state["robot"]["objects"]
        self.assertEqual(len(arm["names"]), 17)
        self.assertFalse(any(name.endswith("_free") for name in arm["names"]))
        self.assertEqual(
            [obj["name"] for obj in objects],
            ["task_red_cube", "task_green_box", "task_blue_cylinder"],
        )
        self.assertEqual(objects, self.manipulator.scene_objects())
        for obj in objects:
            self.assertEqual(len(obj["position"]), 3)
            self.assertEqual(len(obj["quaternion"]), 4)
            self.assertTrue(obj["on_table"])
            self.assertFalse(obj["grasped"])

    def test_bridge_state_without_provider_keeps_protocol_compatible(self) -> None:
        client = self.bridge_client.BridgeClient(
            self.model, self.data, self.lock, lambda: None, "ws://unused",
        )
        self.assertEqual(client.build_state()["robot"]["objects"], [])

    def test_urdf_has_massless_dummy_root_and_preserves_base_link(self) -> None:
        robot = ET.parse(ROOT / "urdf" / "piper_linker_o6_right.urdf").getroot()
        links = {link.get("name"): link for link in robot.findall("link")}
        joints = {joint.get("name"): joint for joint in robot.findall("joint")}
        children = {j.find("child").get("link") for j in joints.values()}
        self.assertEqual(set(links) - children, {"base_link_dummy"})
        self.assertIsNone(links["base_link_dummy"].find("inertial"))
        self.assertEqual(
            links["base_link"].find("inertial/mass").get("value"), "1.02",
        )
        joint = joints["base_link_dummy_joint"]
        self.assertEqual(joint.get("type"), "fixed")
        self.assertEqual(joint.find("parent").get("link"), "base_link_dummy")
        self.assertEqual(joint.find("child").get("link"), "base_link")

    def test_docker_contract_is_documented_and_checked(self) -> None:
        launcher = (ROOT / "ros" / "run_bridge.sh").read_text(encoding="utf-8")
        for needle in (
            "HostConfig.IpcMode", "--ipc host", "--user", "HOME",
            "id -u", "id -g",
        ):
            self.assertIn(needle, launcher)
        readme = (ROOT / "README.md").read_text(encoding="utf-8")
        self.assertIn("--ipc host", readme)
        self.assertIn('-e HOME=/tmp', readme)
        self.assertIn("task_objects", readme)
        # 统一使用上游通用 Humble 镜像标签，不再引用旧的本机定制标签。
        self.assertIn("robonix-ros:humble sleep infinity", launcher)
        self.assertNotIn("robonix-ros:humble-wyh", launcher)
        self.assertIn("robonix-ros:humble sleep infinity", readme)
        self.assertNotIn("robonix-ros:humble-wyh", readme)
        start = (ROOT / "start.sh").read_text(encoding="utf-8")
        self.assertIn("robonix-ros:humble sleep infinity", start)
        self.assertNotIn("robonix-ros:humble-wyh", start)
        # 容器名统一为上游标准名；首装依赖在容器内临时提权为 root，
        # 但 bridge/RSP 仍在同宿主 UID:GID + 可写 HOME 下运行。
        for rel in (
            "start.sh", "stop.sh", "ros/run_bridge.sh",
            "scripts/start-primitive.sh", "scripts/stop-primitive.sh",
            "robonix_manifest.yaml",
        ):
            text = (ROOT / rel).read_text(encoding="utf-8")
            self.assertIn("robonix-ros-humble", text, rel)
            self.assertNotIn("robonix_ros_wyh", text, rel)
        self.assertIn('docker exec -u 0 "$CONTAINER"', launcher)
        self.assertIn("python3 -m pip install", launcher)

    def test_async_skill_companions_use_unique_mcp_aliases(self) -> None:
        """robonix-api>=1.1.0 拒绝重复 MCP leaf；pick/place 的异步 companion 要走 aliases。"""
        source = (ROOT / "skills" / "piper_linker" / "piper_linker" / "main.py").read_text(
            encoding="utf-8"
        )
        for companion in ("status", "cancel"):
            self.assertIn(
                f'aliases=("robonix/skill/manipulation/place_object/{companion}",)',
                source,
            )
            self.assertEqual(
                source.count(f'@skill.mcp("robonix/skill/manipulation/place_object/{companion}")'),
                0,
            )
            self.assertEqual(
                source.count(f'@skill.mcp("robonix/skill/manipulation/pick_object/{companion}")'),
                0,
            )
            self.assertIn(
                f'"robonix/skill/manipulation/pick_object/{companion}"',
                source,
            )


if __name__ == "__main__":
    unittest.main()

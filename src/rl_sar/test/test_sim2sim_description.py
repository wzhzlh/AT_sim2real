"""Check generated ros2_control descriptions against the repository's actual MJCF models."""
import ctypes
import importlib.util
import json
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location(
    "sim_launch", ROOT / "src/rl_sar/launch/sim2sim_ros2_control.launch.py"
)
LAUNCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH)


class DescriptionTest(unittest.TestCase):
    def test_all_registered_robots(self):
        library = ROOT / "library/mujoco/lib/libmujoco.so.3.2.7"
        mujoco = ctypes.CDLL(str(library)) if library.exists() else None
        if mujoco:
            mujoco.mj_loadXML.argtypes = [ctypes.c_char_p, ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
            mujoco.mj_loadXML.restype = ctypes.c_void_p
            mujoco.mj_name2id.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_char_p]
            mujoco.mj_deleteModel.argtypes = [ctypes.c_void_p]
        for robot in ("atdog", "atdog2", "atdog3", "dog_w1"):
            with self.subTest(robot=robot):
                directory = ROOT / "src/rl_sar_zoo" / (robot + "_description")
                description, rate = LAUNCH.make_description(directory, ROOT / "policy", robot, "scene", True)
                control = ET.fromstring(description).find("ros2_control")
                config = yaml.safe_load((ROOT / "policy" / robot / "base.yaml").read_text())[robot]
                self.assertEqual(rate, 500 if robot == "dog_w1" else 200)
                self.assertEqual([j.get("name") for j in control.findall("joint")], config["joint_names"])
                self.assertEqual(len(control.findall("joint/command_interface[@name='effort']")), config["num_of_dofs"])
                self.assertEqual(len(control.findall("sensor/state_interface")), 10)
                self.assertEqual(control.find("hardware/param[@name='linear_acceleration_mjcf_suffix']").text, "_acc")
                if robot == "dog_w1":
                    mjcf = ET.parse(directory / "mjcf/dog_w1.xml").getroot()
                    # 固定地图已嵌入模型，统一场景的桩顶和沟沿必须与导出坐标一致。
                    meta = json.loads((ROOT / "policy/dog_w1/stones/policy_metadata.json").read_text())
                    scene = ET.parse(directory / "mjcf/scene.xml")
                    layout = scene.find(".//body[@name='plum_piles']")
                    contract = meta["elevation_contract"]
                    platforms = layout.findall("geom")[::7]
                    self.assertEqual([float(g.get("pos").split()[0]) for g in platforms], contract["platform_centers_x_m"])
                    for g in platforms:
                        self.assertEqual(list(map(float, g.get("size").split())), [contract["platform_size_m"] / 2] * 2 + [.1])
                    self.assertEqual(list(map(float, layout.get("pos").split())), [2.98, 1.9, 0.])
                    tops = []
                    for geom in layout.findall("geom")[1:-1]:
                        x, y, z = map(float, geom.get("pos").split())
                        size = list(map(float, geom.get("size").split()))
                        self.assertEqual(size, [.1, .1, .1])
                        tops.append([x, y, z + size[2]])
                    self.assertEqual(tops, meta["elevation_contract"]["fixed_tops_m"])
                    gap = json.loads((ROOT / "policy/dog_w1/gap/policy_metadata.json").read_text())
                    ditch = scene.find(".//body[@name='ditch']").findall("geom")
                    for g, sign, edge in zip((ditch[1], ditch[6]), (1, -1), gap["elevation_contract"]["gap_edges_m"]):
                        x, y, z = map(float, g.get("pos").split())
                        sx, sy, sz = map(float, g.get("size").split())
                        self.assertEqual([round(x + 6 + sign * sx, 6), y + 2, z + sz], edge)
                    site = mjcf.find(".//body[@name='base']/site[@name='mid360']")
                    self.assertEqual(site.get("pos"), "0.15 0 0.20")
                    self.assertEqual(site.get("quat"), "0 1 0 0")
                    mount = ET.fromstring(description).find("joint[@name='base_to_mid360']")
                    self.assertEqual(mount.get("type"), "fixed")
                    self.assertEqual(mount.find("parent").get("link"), "base")
                    self.assertEqual(mount.find("child").get("link"), "mid360")
                    self.assertEqual(mount.find("origin").attrib, {"xyz": "0.15 0 0.20", "rpy": "3.141592653589793 0 0"})
                    self.assertEqual(ET.fromstring(description).find("joint[@name='world_to_base']").get("type"), "floating")
                    self.assertEqual(len(control.findall("joint/state_interface/param[@name='initial_value']")), 16)
                    self.assertEqual({m.get("joint") for m in mjcf.findall("actuator/motor")}, set(config["joint_names"]))
                if not mujoco:
                    continue
                error = ctypes.create_string_buffer(2048)
                path = control.find("hardware/param[@name='mujoco_model']").text
                model = mujoco.mj_loadXML(path.encode(), None, error, len(error))
                self.assertTrue(model, error.value.decode())
                try:
                    # MuJoCo mjtObj: joint=3, sensor=20.
                    for joint in config["joint_names"]:
                        self.assertGreaterEqual(mujoco.mj_name2id(model, 3, joint.encode()), 0, joint)
                    for sensor in ("imu_quat", "imu_gyro", "imu_acc"):
                        self.assertGreaterEqual(mujoco.mj_name2id(model, 20, sensor.encode()), 0, sensor)
                finally:
                    mujoco.mj_deleteModel(model)


if __name__ == "__main__":
    unittest.main()

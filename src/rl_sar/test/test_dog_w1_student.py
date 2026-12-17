"""隔离 ROS 话题，将双输入推理与本地 TorchScript 的结果逐维对照。"""
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

@pytest.mark.parametrize("suffix", ["onnx", "pt"])
def test_student(suffix, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    rclpy.init(args=[])
    node = rclpy.create_node("test_student")
    prefix = f"/test_student_{os.getpid()}_{suffix}/"
    folder = Path(os.getenv("STUDENT_MODEL_DIR", Path(__file__).resolve().parents[3] / "policy/dog_w1/stones"))
    model = folder / ("policy." + suffix)
    # 参考值随学生权重变化，不能沿用旧版 32×20 模型的输出。
    if (folder / "expected.json").exists():
        empty, patch = json.loads((folder / "expected.json").read_text())
    else:
        import torch
        reference = torch.jit.load(str(folder / "policy.pt"), map_location="cpu").eval()
        h = torch.arange(354).float().reshape(1, -1) / 512
        g = torch.zeros(1, 2, 48, 48)
        empty = reference(h, g)[0].tolist()
        g[0, 0, 3:23, 4:11] = -.375
        g[0, 1, 3:23, 4:11] = 1
        patch = reference(h, g)[0].tolist()
    args = [os.environ["STUDENT_EXECUTABLE"], "--ros-args", "-p", f"model_path:={model}"]
    for topic in ("lidar_elevation", "policy_history", "student_joint_actions"):
        args.extend(["-r", f"/dog_w1/{topic}:={prefix}{topic}"])
    grid = node.create_publisher(Image, prefix + "lidar_elevation", qos_profile_sensor_data)
    history = node.create_publisher(Float32MultiArray, prefix + "policy_history", qos_profile_sensor_data)
    received = []
    sub = node.create_subscription(Float32MultiArray, prefix + "student_joint_actions", received.append, 1)
    process = subprocess.Popen(args)
    try:
        deadline = time.monotonic() + 12
        while not (grid.get_subscription_count() and history.get_subscription_count() and node.count_publishers(prefix + "student_joint_actions")):
            assert process.poll() is None and time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.05)
        obs = Float32MultiArray(data=[i / 512 for i in range(354)])
        obs.layout.dim = [MultiArrayDimension(label=json.loads((folder / "metadata.yaml").read_text())["proprio_layout"], size=354, stride=354)]
        msg = Image(height=48, width=48, encoding="32FC2", step=392)
        msg.header.frame_id = "mid360_yaw"
        data = bytearray(msg.step * 48)
        for x in range(48):
            for y in range(48):
                struct.pack_into("<ff", data, x * msg.step + y * 8, float("nan"), 0)

        def check(expected=None, age=0, send=True):
            received.clear()
            if send:
                msg.header.stamp = (node.get_clock().now() - rclpy.duration.Duration(seconds=age)).to_msg()
                msg.data = bytes(data)
                grid.publish(msg)
                time.sleep(.04)
            history.publish(obs)
            rclpy.spin_once(node, timeout_sec=.15 if expected is None else 1)
            if expected is None:
                assert not received
            else:
                assert list(received[0].data) == pytest.approx(expected, abs=2e-5)

        check(send=False)
        check(empty)
        for x in range(3, 23):
            for y in range(4, 11):
                struct.pack_into("<ff", data, x * msg.step + y * 8, -.375, 1)
        check(patch)
        msg.width = 19
        check()
        msg.width = 48
        check(age=1)
        struct.pack_into("<ff", data, 0, float("nan"), 1)
        check()
        struct.pack_into("<ff", data, 0, 0, 0)
        check(patch)
        time.sleep(.35)
        check(send=False)
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()

"""隔离 ROS 话题，将双输入推理与本地 TorchScript 的结果逐维对照。"""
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

# student_4200，历史 arange(354)/512，全未知和非对称矩形两种栅格。
EMPTY = [42.5620842, -7.48281574, 1.02176332, -32.1725998, -5.94245911, -8.50925827,
         -18.1551361, -10.486145, -9.04609585, 4.98805475, -11.9141331, -11.3531132,
         -2.4000001, 2.4000001, -2.4000001, 2.4000001]
PATCH = [35.8267517, -7.47721481, 1.83550429, -34.8175964, -5.18676662, -9.30331039,
         -15.685008, -10.3998642, -9.28794003, 2.14250612, -11.9297638, -12.0345974,
         -2.4000001, 2.4000001, -2.4000001, 2.4000001]


@pytest.mark.parametrize("suffix", ["onnx", "pt"])
def test_student(suffix, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    rclpy.init(args=[])
    node = rclpy.create_node("test_student")
    prefix = f"/test_student_{os.getpid()}_{suffix}/"
    model = Path(__file__).resolve().parents[3] / "policy/dog_w1/stones" / ("policy." + suffix)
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
        obs.layout.dim = [MultiArrayDimension(label="stones_motor_feedback_v1", size=354, stride=354)]
        msg = Image(height=32, width=20, encoding="32FC2", step=168)
        msg.header.frame_id = "base_yaw"
        data = bytearray(msg.step * 32)
        for x in range(32):
            for y in range(20):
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
        check(EMPTY)
        for x in range(3, 23):
            for y in range(4, 11):
                struct.pack_into("<ff", data, x * msg.step + y * 8, -.375, 1)
        check(PATCH)
        msg.width = 19
        check()
        msg.width = 20
        check(age=1)
        struct.pack_into("<ff", data, 0, float("nan"), 1)
        check()
        struct.pack_into("<ff", data, 0, 0, 0)
        check(PATCH)
        time.sleep(.35)
        check(send=False)
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()

#!/usr/bin/env python3
"""Forward terminal keys to the ros2_control sim2sim controller."""
import os
import select
import sys
import termios
import tty

import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("sim2sim_keyboard")
    node.declare_parameter("terminal_device", "")
    terminal_device = node.get_parameter("terminal_device").value
    # launch gives child processes pipes for stdin. Open the launching terminal
    # explicitly so the keyboard and simulation can share one terminal.
    terminal = open(terminal_device, "r") if terminal_device else sys.stdin
    publisher = node.create_publisher(String, "/rl_sim/keyboard", 10)
    if node.declare_parameter("robot_name", "").value == "dog_w1":
        print("0 stand, 1 walk, 2 sand, 3 bridge, 4 gap, 5 stones, 6 tires, 7 wall, 8 slope, 9 bar, K check, L down, P passive")
    else:
        print("0: stand up, 1: locomotion, 2–8: skills, 9: get down, P: passive")
    print("W/S: forward, A/D: lateral, Q/E: yaw, Space: zero velocity, Ctrl+C: exit")
    print("Use the MuJoCo viewer to pause/reset the simulation.")
    settings = termios.tcgetattr(terminal)
    try:
        tty.setcbreak(terminal.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            if select.select([terminal], [], [], 0.05)[0]:
                key = os.read(terminal.fileno(), 1).decode("ascii", errors="ignore")
                if key == "\x03":
                    break
                publisher.publish(String(data=key))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        termios.tcsetattr(terminal, termios.TCSADRAIN, settings)
        if terminal is not sys.stdin:
            terminal.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

"""Run the existing RL policies through mujoco_ros2_control (ROS 2 Humble)."""
from pathlib import Path
import math
import os
import sys
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile


IMU_INTERFACES = [
    "orientation.w", "orientation.x", "orientation.y", "orientation.z",
    "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
    "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z",
]


def make_description(description_dir, policy_dir, robot, scene, headless, sim_speed_factor="1.0"):
    """Add ros2_control to the existing URDF; keep the original MJCF scene."""
    description_dir, policy_dir = Path(description_dir), Path(policy_dir)
    with (policy_dir / robot / "base.yaml").open() as stream:
        config = yaml.safe_load(stream)[robot]
    joints = config["joint_names"]
    if len(joints) != config["num_of_dofs"] or len(set(joints)) != len(joints):
        raise ValueError("joint_names must contain num_of_dofs unique names")
    dt = float(config["dt"])
    if dt <= 0 or not math.isfinite(dt) or config["decimation"] < 1:
        raise ValueError("dt and decimation must be positive")
    rate = round(1.0 / dt)
    if not math.isclose(rate * dt, 1.0, abs_tol=1e-6):
        raise ValueError("dt must correspond to an integer controller-manager update rate")
    urdfs = sorted((description_dir / "urdf").glob("*.urdf"))
    if len(urdfs) != 1:
        raise ValueError(f"Expected one URDF under {description_dir / 'urdf'}")
    model = (description_dir / "mjcf" / (scene + ".xml")).resolve()
    if not model.is_file():
        raise FileNotFoundError(model)
    root = ET.parse(urdfs[0]).getroot()
    urdf_joints = {joint.attrib["name"] for joint in root.findall("joint")}
    missing = set(joints) - urdf_joints
    if missing:
        raise ValueError(f"Policy joints missing in URDF: {sorted(missing)}")
    if robot == "dog_w1":
        # 按 MuJoCo 默认 2 ms 步长刷新力矩，状态机和策略仍按 YAML 调度。
        rate = 500
        # The display URDF pins the base to world; the simulation uses a free base.
        root_joint = root.find("joint[@name='world_to_base']")
        if root_joint is not None:
            root_joint.set("type", "floating")
    # Exported URDFs still refer to the original SolidWorks package (dog/dog2/dog3).
    for mesh in root.findall(".//mesh"):
        uri = mesh.get("filename", "")
        if uri.startswith("package://"):
            relative = uri[len("package://"):].split("/", 1)[1]
            mesh.set("filename", f"package://{robot}_description/{relative}")
    for element in root.findall("ros2_control"):
        root.remove(element)
    control = ET.SubElement(root, "ros2_control", name="MujocoSystem", type="system")
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = "mujoco_ros2_control/MujocoSystemInterface"
    for name, value in {
        "mujoco_model": str(model), "headless": str(headless).lower(),
        "sim_speed_factor": sim_speed_factor, "linear_acceleration_mjcf_suffix": "_acc",
    }.items():
        ET.SubElement(hardware, "param", name=name).text = value
    if robot == "dog_w1":
        ET.SubElement(hardware, "param", name="odom_free_joint_name").text = "float_joint"
    for index, name in enumerate(joints):
        joint = ET.SubElement(control, "joint", name=name)
        ET.SubElement(joint, "command_interface", name="effort")
        for field in ("position", "velocity", "effort"):
            interface = ET.SubElement(joint, "state_interface", name=field)
            if robot == "dog_w1" and field == "position":
                ET.SubElement(interface, "param", name="initial_value").text = str(config["default_dof_pos"][index])
    sensor = ET.SubElement(control, "sensor", name="imu")
    ET.SubElement(sensor, "param", name="mujoco_type").text = "imu"
    ET.SubElement(sensor, "param", name="mujoco_sensor_name").text = "imu"
    for field in IMU_INTERFACES:
        ET.SubElement(sensor, "state_interface", name=field)
    return ET.tostring(root, encoding="unicode"), rate


def launch_setup(context):
    robot = LaunchConfiguration("robot_name").perform(context)
    scene = LaunchConfiguration("scene_name").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    share = Path(get_package_share_directory("rl_sar"))
    if robot == "dog_w1":
        spawn = {
            "scene": "0 0 0.35",
            "scene_gap": "-6 -2 0.71",
            "scene_stone": "3.18 1.9 0.55",
            "scene_stones": "3.18 1.9 0.55",
        }
        if scene not in spawn:
            raise ValueError(f"dog_w1 出生点可选 {', '.join(spawn)}")
        position = spawn[scene]
        scene = "scene"
    description, rate = make_description(
        get_package_share_directory(robot + "_description"), share / "policy", robot, scene, headless,
        LaunchConfiguration("sim_speed_factor").perform(context)
    )
    scene_files = None
    if robot == "dog_w1":
        # 同步初始姿态和复位关键帧，保持原模型不变。
        scene_files = tempfile.TemporaryDirectory(prefix="dog_w1_scene_")
        folder = Path(scene_files.name)
        root = ET.fromstring(description)
        param = root.find("./ros2_control/hardware/param[@name='mujoco_model']")
        source = Path(param.text)
        model = ET.parse(source.parent / "dog_w1.xml")
        model.find("./worldbody/body[@name='base']").set("pos", position)
        home = model.find("./keyframe/key[@name='home']")
        home.set("qpos", position + " " + home.get("qpos").split(maxsplit=3)[3])
        model.find("compiler").set("meshdir", str(source.parent / "assets"))
        model.write(folder / "dog_w1.xml")
        (folder / source.name).write_bytes(source.read_bytes())
        param.text = str(folder / source.name)
        description = ET.tostring(root, encoding="unicode")
    robot_description = {"robot_description": ParameterValue(description, value_type=str)}
    manager = Node(
        package="mujoco_ros2_control", executable="ros2_control_node", output="screen",
        parameters=[robot_description, {
            "use_sim_time": True, "update_rate": rate,
            "rl_sim_controller.type": "rl_sar/RLSimController",
            "joint_state_broadcaster.type": "joint_state_broadcaster/JointStateBroadcaster",
        }],
        remappings=[("~/robot_description", "/robot_description")],
        on_exit=Shutdown(),
    )
    controller_parameters = ParameterFile(share / "config" / "sim2sim_ros2_control.yaml", allow_substs=True)
    controller_parameters_path = str(controller_parameters.evaluate(context))
    controller = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=["rl_sim_controller", "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "120", "--param-file", controller_parameters_path],
    )
    broadcaster = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "120"],
    )
    optional_nodes = []
    if LaunchConfiguration("keyboard").perform(context).lower() == "true" and sys.stdin.isatty():
        keyboard = Node(
            package="rl_sar", executable="sim2sim_keyboard.py", output="screen",
            parameters=[{"terminal_device": os.ttyname(sys.stdin.fileno()), "robot_name": robot}],
            emulate_tty=True,
        )
        # Wait until activation finishes so startup keystrokes cannot be lost.
        optional_nodes.append(RegisterEventHandler(OnProcessExit(
            target_action=controller,
            on_exit=lambda event, context: [keyboard] if event.returncode == 0 else [],
        )))
    return optional_nodes + [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[robot_description, {"use_sim_time": True}]),
        manager,
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: controller_parameters.cleanup()),
            OpaqueFunction(function=lambda context: scene_files.cleanup() if scene_files else None)
        ])),
        RegisterEventHandler(OnProcessExit(target_action=broadcaster, on_exit=[controller])),
        broadcaster,
    ]


def generate_launch_description():
    return LaunchDescription([
        # 屏蔽同域其它机器或残留实例发布的 /clock，避免控制器收到混合仿真时间。
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        DeclareLaunchArgument("robot_name", default_value="atdog3", choices=["atdog", "atdog2", "atdog3", "dog_w1"]),
        DeclareLaunchArgument("localization_source", default_value="sim", choices=["sim", "stones", "gap"]),
        DeclareLaunchArgument("scene_name", default_value="scene"),
        DeclareLaunchArgument("sim_speed_factor", default_value="1.0", choices=["1.0", "0.5", "0.25"]),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("keyboard", default_value="true", choices=["true", "false"],
                              description="Read keys from this terminal after controller activation"),
        OpaqueFunction(function=launch_setup),
    ])

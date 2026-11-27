from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare("dog_w1_description")

    rviz_config = LaunchConfiguration("rviz_config")
    use_joint_gui = LaunchConfiguration("use_joint_gui")

    declare_rviz_config = DeclareLaunchArgument(
        "rviz_config",
        default_value=PathJoinSubstitution([pkg_share, "rviz", "dog_w1.rviz"]),
        description="RViz2 configuration file",
    )
    declare_use_joint_gui = DeclareLaunchArgument(
        "use_joint_gui",
        default_value="true",
        description="Start joint_state_publisher_gui to tune the zero pose",
    )

    urdf_file = PathJoinSubstitution([pkg_share, "urdf", "dog_w1.urdf"])
    robot_description = Command(["cat ", urdf_file])
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": ParameterValue(robot_description, value_type=str)}],
    )

    joint_state_publisher_gui = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        condition=IfCondition(use_joint_gui),
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        output="screen",
    )

    return LaunchDescription([
        declare_rviz_config,
        declare_use_joint_gui,
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz2,
    ])

import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def load_yaml(file_path):
    if not os.path.exists(file_path):
        raise FileNotFoundError(f"File not found: {file_path}")
    with open(file_path, "r") as file:
        return yaml.safe_load(file)


def generate_nodes(context):
    config_file_name = LaunchConfiguration("config_file").perform(context)
    package_config_dir = FindPackageShare("franka_gripper_manager").perform(context)
    config_file = os.path.join(package_config_dir, "config", config_file_name)
    configs = load_yaml(config_file)

    nodes = []

    for item_name, config in configs.items():
        namespace = str(config["namespace"])

        # === 1. 原来的 gripper_client（不改） ===
        nodes.append(
            Node(
                package="franka_gripper_manager",
                executable="franka_gripper_client",
                name="franka_gripper_client",
                namespace=namespace,
                output="screen",
                parameters=[{"namespace": namespace}],
            )
        )

        # === 2. 新加：你的 gripper_wrapper_launch.py ===
        # 不从 YAML 里取 robot_ip，保持原来的行为不变；
        # gripper_wrapper_launch.py 会使用自己内部的默认 robot_ip，
        # 或者你以后自己给它加一个全局 LaunchArgument 也行。
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("franka_gripper_wrapper"),
                            "launch",
                            "gripper_wrapper_launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    # 如果你的 gripper_wrapper_launch.py 支持 namespace 参数就传进去
                    "namespace": namespace,
                }.items(),
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="example_fr3_config_franka_hand.yaml",
                description="Path to the franka_gripper_manager configuration file to load",
            ),
            OpaqueFunction(function=generate_nodes),
        ]
    )

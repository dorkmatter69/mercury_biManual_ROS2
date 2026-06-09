from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def _load_yaml(path: Path) -> dict:
    with path.open("r", encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def generate_launch_description():
    description_share = Path(get_package_share_directory("mercury_description"))
    config_share = Path(get_package_share_directory("mercury_b1_moveit_config"))

    urdf_path = description_share / "urdf" / "mercury_b1" / "mercury_b1.urdf"
    srdf_path = config_share / "config" / "mercury_b1.srdf"
    kinematics_path = config_share / "config" / "kinematics.yaml"
    joint_limits_path = config_share / "config" / "joint_limits.yaml"
    ompl_path = config_share / "config" / "ompl_planning.yaml"
    rviz_path = config_share / "config" / "moveit.rviz"

    robot_description = {"robot_description": urdf_path.read_text(encoding="utf-8")}
    robot_description_semantic = {"robot_description_semantic": srdf_path.read_text(encoding="utf-8")}
    robot_description_kinematics = {"robot_description_kinematics": _load_yaml(kinematics_path)}
    robot_description_planning = {"robot_description_planning": _load_yaml(joint_limits_path)}
    planning_pipelines = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": _load_yaml(ompl_path),
    }

    common_parameters = [
        robot_description,
        robot_description_semantic,
        robot_description_kinematics,
        robot_description_planning,
        planning_pipelines,
        {"use_sim_time": False},
    ]

    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[robot_description],
                output="screen",
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                parameters=common_parameters,
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", str(rviz_path)],
                parameters=common_parameters,
                output="screen",
            ),
        ]
    )

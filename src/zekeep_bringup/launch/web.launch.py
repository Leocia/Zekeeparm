"""Unified web stack launch: 3D web server, rosbridge, AI text agent, MoveIt, tasks, and vision."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_share = FindPackageShare("zekeep_bringup")
    web_server = PathJoinSubstitution([bringup_share, "web", "server.js"])
    rosbridge_launch = PathJoinSubstitution(
        [FindPackageShare("rosbridge_server"), "launch", "rosbridge_websocket_launch.xml"]
    )
    moveit_launch = PathJoinSubstitution(
        [FindPackageShare("zekeep_moveit_config"), "launch", "hardware.launch.py"]
    )
    web_tasks_launch = PathJoinSubstitution([bringup_share, "launch", "web_tasks.launch.py"])

    defaults = {
        "use_rviz": "false",
        "grasp_backend": "yolo-graspnet",
        "perception_root": PathJoinSubstitution([
            EnvironmentVariable("ZKEEP_WS", default_value=str(Path.cwd())),
            "src", "zekeep_grasp",
        ]),
        "perception_config": "config/default.yaml",
        "python_executable": EnvironmentVariable("ZKEEP_VISION_PYTHON", default_value="python3"),
        "llm_proxy_url": EnvironmentVariable("ZKEEP_LLM_PROXY_URL", default_value=""),
    }

    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        # 1. rosbridge websocket server (ws://127.0.0.1:9090)
        GroupAction(
            scoped=True,
            actions=[
                SetEnvironmentVariable("PATH", ["/usr/bin:", EnvironmentVariable("PATH")]),
                IncludeLaunchDescription(
                    AnyLaunchDescriptionSource(rosbridge_launch),
                    launch_arguments={
                        "port": "9090",
                        "address": "127.0.0.1",
                        "topics_glob": '"[/zekeep/*,/joint_states,/tf,/tf_static,/camera/color/*,/gemini305g/color/*]"',
                        "services_glob": '"[/zekeep/*,/rosapi/*,/ZekeepController/get_parameters,/compute_ik]"',
                        "params_glob": '"[/__web_parameters_disabled__]"',
                    }.items(),
                ),
            ],
        ),
        # 2. Local Node.js 3D web console (http://127.0.0.1:3001)
        ExecuteProcess(
            cmd=[FindExecutable(name="node"), web_server],
            output="screen",
        ),
        # 3. Local AI / MCP text planner (http://127.0.0.1:8082, motion authorized)
        ExecuteProcess(
            cmd=["/usr/bin/python3", "-m", "zekeep_llm.web_agent", "--motion-authorized"],
            additional_env={"ZKEEP_LLM_PROXY_URL": LaunchConfiguration("llm_proxy_url")},
            output="screen",
        ),
        # 4. MoveIt 2 planning & worktable collision check
        GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(moveit_launch),
                    launch_arguments={
                        "arm_namespace": "zekeep",
                        "use_rviz": LaunchConfiguration("use_rviz"),
                        "publish_worktable": "true",
                        "shutdown_on_moveit_exit": "false",
                    }.items(),
                ),
            ],
        ),
        # 5. Web tasks + YOLO/GraspNet RGB-D vision
        GroupAction(
            scoped=True,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(web_tasks_launch),
                    launch_arguments={
                        "start_vision": "true",
                        "motion_authorized": "true",
                        "grasp_geometry_confirmed": "false",
                        "grasp_backend": LaunchConfiguration("grasp_backend"),
                        "perception_root": LaunchConfiguration("perception_root"),
                        "perception_config": LaunchConfiguration("perception_config"),
                        "python_executable": LaunchConfiguration("python_executable"),
                    }.items(),
                ),
            ],
        ),
    ])

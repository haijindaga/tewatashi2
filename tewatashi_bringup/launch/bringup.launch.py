"""Start everything with one command.

  ros2 launch tewatashi_bringup bringup.launch.py                 # mock hardware
  ros2 launch tewatashi_bringup bringup.launch.py \
      use_fake_hardware:=false robot_ip:=<IP> kinematics_params_file:=<yaml> \
      use_camera:=true

Started:
  driver (ur_robot_driver via tewatashi_control), move_group, RViz,
  task node (YASMIN), SAM3 server (perception venv), yasmin_viewer,
  web_video_server (images for the panel), rosbridge, and a static web server for
  the operator panel at http://127.0.0.1:8080 .
  With use_camera:=true also the D435 (realsense2_camera): colour and depth
  aligned to colour under /camera/camera/... , and the coloured point cloud
  /camera/camera/depth_registered/points (pointcloud.launch.py). The driver publishes the optical
  frames below camera_link; the URDF gives tool0 -> camera_link.
All network services listen on 127.0.0.1 only.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    control = get_package_share_directory("tewatashi_control")
    moveit = get_package_share_directory("tewatashi_moveit_config")
    task = get_package_share_directory("tewatashi_task")

    use_fake = LaunchConfiguration("use_fake_hardware")
    panel_port = LaunchConfiguration("panel_port")

    args = [
        DeclareLaunchArgument("use_fake_hardware", default_value="true",
                              description="true: mock hardware (default), false: real robot"),
        DeclareLaunchArgument("robot_ip", default_value="yyy.yyy.yyy.yyy"),
        DeclareLaunchArgument(
            "kinematics_params_file",
            default_value=os.path.join(control, "config", "ur7e", "default_kinematics.yaml"),
            description="Calibration extracted with ur_calibration (real robot)"),
        DeclareLaunchArgument("panel_port", default_value="8080"),
        DeclareLaunchArgument("open_browser", default_value="true"),
        DeclareLaunchArgument("use_camera", default_value="false",
                              description="start the wrist D435 (realsense2_camera)"),
        DeclareLaunchArgument("graspgenx_root", default_value="~/GraspGenX",
                              description="official GraspGenX checkout"),
        DeclareLaunchArgument("use_perception", default_value="true",
                              description="start the perception nodes (needs the venv)"),
        DeclareLaunchArgument(
            "perception_python",
            default_value=PathJoinSubstitution([
                EnvironmentVariable("HOME"),
                "projects/handover_ws/venv_perception/bin/python"]),
            description="Python of the perception venv (torch, transformers)"),
    ]

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(control, "launch", "start_robot.launch.py")),
        launch_arguments={
            "use_fake_hardware": use_fake,
            "robot_ip": LaunchConfiguration("robot_ip"),
            "kinematics_params_file": LaunchConfiguration("kinematics_params_file"),
            "launch_rviz": "false",
        }.items(),
    )
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit, "launch", "move_group.launch.py")))
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(moveit, "launch", "moveit_rviz.launch.py")))

    realsense = get_package_share_directory("realsense2_camera")
    # camera_name "camera" -> frames camera_link, camera_color_optical_frame, ...
    # (camera_link is the URDF link on the wrist), topics /camera/camera/... .
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(realsense, "launch", "rs_launch.py")),
        launch_arguments={
            "camera_name": "camera",
            "camera_namespace": "camera",
            "enable_depth": "true",
            "align_depth.enable": "true",
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_camera")),
    )
    # Coloured point cloud (depth_image_proc); computed only while the RViz
    # "CameraPointCloud" display (off by default) is switched on.
    pointcloud = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("tewatashi_bringup"),
                         "launch", "pointcloud.launch.py")),
        condition=IfCondition(LaunchConfiguration("use_camera")),
    )

    task_node = Node(
        package="tewatashi_task",
        executable="task_node",
        name="tewatashi_task",
        output="screen",
        parameters=[
            os.path.join(task, "config", "task.yaml"),
            {"use_fake_hardware": ParameterValue(use_fake, value_type=bool),
             "enable_pick_preview": ParameterValue(LaunchConfiguration("use_perception"), value_type=bool),
             "preview_graspgenx_root": LaunchConfiguration("graspgenx_root")},
        ],
    )
    # Perception (SAM3, object point cloud, GraspGenX). Python nodes run with
    # the venv's Python (ROS docs: "Using Python Packages with ROS 2"); rclpy
    # etc. still come from the sourced workspace.
    perception_nodes = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("tewatashi_bringup"),
                         "launch", "perception.launch.py")),
        launch_arguments={
            "perception_python": LaunchConfiguration("perception_python"),
            "graspgenx_root": LaunchConfiguration("graspgenx_root"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_perception")),
    )
    panel = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("tewatashi_bringup"), "launch", "panel.launch.py")),
        launch_arguments={"panel_port": panel_port, "open_browser": LaunchConfiguration("open_browser"),
                          "panel_replay": "false"}.items(),
    )

    return LaunchDescription(
        args + [driver, move_group, rviz, camera, pointcloud, task_node, perception_nodes, panel]
    )

"""Replay a recorded scene: robot pose, camera images and point cloud in RViz.

No robot, no driver. Optional MoveIt planning only (grasp_preview:=true).
  - ros2 bag play --clock publishes the recorded time; TF and perception use
    use_sim_time. Panel and FSM monitoring continue on wall time.
  - Only /joint_states and the camera topics are played. The recorded /tf and
    /tf_static are NOT played: robot_state_publisher recomputes TF from the
    CURRENT URDF (latest hand-eye result, table), so an old recording is shown
    with the current calibration.
  - The camera's own frames (camera_link -> camera_color_frame ->
    camera_color_optical_frame) are normally published by the realsense
    driver, which does not run here, so they are published as static
    transforms with the values the driver published for this D435 (factory
    extrinsics, read from desk_scene_02's /tf_static).
  - The point cloud comes from pointcloud.launch.py (depth_image_proc).
  - Played once (after a 3 s delay so RViz is up); the last frame stays on
    screen. loop:=true repeats it, but RViz resets at every restart.

  - perception:=true also starts the perception nodes (SAM3, object point
    cloud, GraspGenX) and the task node without motion, requests
    /tewatashi_task/perceive (or /preview for grasp_preview) after 8 s, and plays the bag once after 20 s
    (no loop: a looping short bag makes time jump back and RViz reset
    constantly). CAPTURE waits up to 120 s for the first image. With the
    panel, subsequent steps wait for Next by default.

Usage:
  ros2 launch tewatashi_bringup replay.launch.py bag:=$HOME/bags/desk_scene_02
  optional: rate:=0.5  loop:=true  perception:=true
            kinematics_params_file:=<lab_calibration.yaml>
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CAMERA = "/camera/camera"
PLAYED_TOPICS = [
    "/joint_states",
    f"{CAMERA}/color/image_raw",
    f"{CAMERA}/color/camera_info",
    f"{CAMERA}/aligned_depth_to_color/image_raw",
    f"{CAMERA}/aligned_depth_to_color/camera_info",
]


def bag_player(context):
    bag = os.path.expanduser(LaunchConfiguration("bag").perform(context))
    if not os.path.isdir(bag):
        raise RuntimeError(
            f"bag folder not found: {bag} "
            "(give the folder that holds metadata.yaml and the .db3 file)")
    rate = LaunchConfiguration("rate").perform(context)
    loop = LaunchConfiguration("loop").perform(context).lower() in ("true", "1")
    perception = LaunchConfiguration("perception").perform(context).lower() in ("true", "1")
    cmd = ["ros2", "bag", "play", bag, "--clock", "--rate", rate]
    if loop and not perception:
        # --delay applies before every loop; with a short bag that would leave
        # long gaps without images, so loop without it.
        cmd.append("--loop")
    else:
        # Once. Perception: after the perceive request (8 s), so that CAPTURE
        # is already waiting; otherwise just after RViz is up.
        cmd += ["--delay", "20.0" if perception else "3.0"]
    return [ExecuteProcess(cmd=cmd + ["--topics", *PLAYED_TOPICS], output="screen")]


def static_tf(parent, child, xyz, quat):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"static_tf_{child}",
        arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                   "--qx", str(quat[0]), "--qy", str(quat[1]),
                   "--qz", str(quat[2]), "--qw", str(quat[3]),
                   "--frame-id", parent, "--child-frame-id", child],
        parameters=[{"use_sim_time": True}],
    )


def preview_server(context, description):
    if not IfCondition(LaunchConfiguration("grasp_preview")).evaluate(context):
        return []
    if not IfCondition(LaunchConfiguration("perception")).evaluate(context):
        raise RuntimeError("grasp_preview:=true requires perception:=true")
    import yaml
    from moveit_configs_utils import MoveItConfigsBuilder
    # Prevent double compensation when the real mounting transform is added.
    share = FindPackageShare("tewatashi_perception").perform(context)
    with open(os.path.join(share, "config", "graspgenx.yaml"), encoding="utf-8") as f:
        params = yaml.safe_load(f)["graspgenx_generate_grasp_node"]["ros__parameters"]
    if (params["grasp_pose_tool"] != [0, 0, 0, 0, 0, 0, 1]
            or params["default_gripper_name"] != "robotiq_2f_85"):
        raise RuntimeError("preview requires unshifted GraspGenX 2F-85 poses")
    config = (MoveItConfigsBuilder("tewatashi_cell", package_name="tewatashi_moveit_config")
              .planning_pipelines(pipelines=["pilz_industrial_motion_planner"])
              .trajectory_execution(file_path="config/moveit_controllers.yaml",
                                    moveit_manage_controllers=False)
              .to_moveit_configs().to_dict())
    config.update(robot_description=description, use_sim_time=True,
                  allow_trajectory_execution=False, publish_robot_description_semantic=True)
    return [Node(package="moveit_ros_move_group", executable="move_group",
                 parameters=[config], output="screen")]


def generate_launch_description():
    description_file = PathJoinSubstitution(
        [FindPackageShare("tewatashi_description"), "urdf", "tewatashi_cell.urdf.xacro"])
    robot_description = ParameterValue(
        Command(["xacro ", description_file, " ur_type:=ur7e",
                 " kinematics_parameters_file:=", LaunchConfiguration("kinematics_params_file")]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )

    pointcloud = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("tewatashi_bringup"), "launch", "pointcloud.launch.py"])),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    # Published by realsense2_camera for this D435 (see module docstring).
    camera_frames = [
        static_tf("camera_link", "camera_color_frame",
                  (-0.000394, 0.014892, 0.000209), (0.005117, 0.000219, -0.00462, 0.999976)),
        static_tf("camera_color_frame", "camera_color_optical_frame",
                  (0.0, 0.0, 0.0), (-0.5, 0.5, -0.5, 0.5)),
    ]

    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("tewatashi_bringup"), "launch", "perception.launch.py"])),
        launch_arguments={"use_sim_time": "true",
                          "graspgenx_root": LaunchConfiguration("graspgenx_root")}.items(),
        condition=IfCondition(LaunchConfiguration("perception")),
    )
    panel = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("tewatashi_bringup"), "launch", "panel.launch.py"])),
        launch_arguments={"panel_replay": "true",
                          "open_browser": LaunchConfiguration("open_browser")}.items(),
        condition=IfCondition(LaunchConfiguration("panel")),
    )
    task_node = Node(
        package="tewatashi_task",
        executable="task_node",
        name="tewatashi_task",
        output="screen",
        parameters=[
            PathJoinSubstitution([FindPackageShare("tewatashi_task"), "config", "task.yaml"]),
            {"use_sim_time": True, "home_on_startup": False, "use_fake_hardware": True,
             "capture_timeout_sec": 120.0, "replay_mode": True,
             "step_mode": ParameterValue(LaunchConfiguration("step_mode"), value_type=bool),
             "preview_graspgenx_root": LaunchConfiguration("graspgenx_root"),
             "grasp_preview": ParameterValue(LaunchConfiguration("grasp_preview"), value_type=bool)},
        ],
        condition=IfCondition(LaunchConfiguration("perception")),
    )
    def auto_request(context):
        service = "preview" if IfCondition(LaunchConfiguration("grasp_preview")).evaluate(context) else "perceive"
        return [ExecuteProcess(
            cmd=["ros2", "service", "call", f"/tewatashi_task/{service}", "std_srvs/srv/Trigger"],
            output="screen")]

    perceive_request = TimerAction(
        period=8.0,
        actions=[OpaqueFunction(function=auto_request)],
        condition=IfCondition(LaunchConfiguration("perception")),
    )

    # Supply both descriptions directly, including when no move_group runs.
    from ament_index_python.packages import get_package_share_directory
    srdf = os.path.join(get_package_share_directory("tewatashi_moveit_config"),
                        "config", "tewatashi_cell.srdf")
    with open(srdf, encoding="utf-8") as f:
        semantic = ParameterValue(f.read(), value_type=str)
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", PathJoinSubstitution(
            [FindPackageShare("tewatashi_bringup"), "rviz", "replay.rviz"])],
        parameters=[{"use_sim_time": True, "robot_description": robot_description,
                     "robot_description_semantic": semantic}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("bag", description="rosbag folder (holds metadata.yaml)"),
        DeclareLaunchArgument("rate", default_value="1.0", description="playback speed"),
        DeclareLaunchArgument("loop", default_value="false",
                              description="repeat the bag (ignored with perception:=true)"),
        DeclareLaunchArgument("perception", default_value="false",
                              description="start SAM3 / object cloud / GraspGenX and the task node"),
        DeclareLaunchArgument(
            "kinematics_params_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur_description"), "config", "ur7e", "default_kinematics.yaml"]),
            description="robot calibration (lab_calibration.yaml for mm accuracy)"),
        DeclareLaunchArgument("panel", default_value=LaunchConfiguration("perception")),
        DeclareLaunchArgument("step_mode", default_value=LaunchConfiguration("panel"),
                              description="wait between non-motion stages after capture"),
        DeclareLaunchArgument("open_browser", default_value="true"),
        DeclareLaunchArgument("graspgenx_root", default_value="~/GraspGenX"),
        DeclareLaunchArgument("grasp_preview", default_value="false",
                              description="plan approach, grasp and lift without execution"),
        OpaqueFunction(function=preview_server, args=[robot_description]),
        robot_state_publisher,
        *camera_frames,
        pointcloud,
        perception,
        task_node,
        panel,
        perceive_request,
        rviz,
        OpaqueFunction(function=bag_player),
    ])

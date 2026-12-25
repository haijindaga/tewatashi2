"""Local operator panel shared by normal bringup and stationary replay."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    task = get_package_share_directory("tewatashi_task")
    replay = IfCondition(LaunchConfiguration("panel_replay")).evaluate(context)
    panel_port = "8082" if replay else LaunchConfiguration("panel_port").perform(context)
    if not replay and int(panel_port) == 8082:
        raise ValueError("8082 is reserved for replay")
    viewer = Node(
        package="yasmin_viewer",
        executable="yasmin_viewer_node",
        parameters=[{"host": "127.0.0.1", "port": 5001 if replay else 5000}],
    )
    # Streams ROS images to the operator panel (MJPEG over HTTP).
    video = Node(
        package="web_video_server",
        executable="web_video_server",
        parameters=[{"address": "127.0.0.1", "port": 8083 if replay else 8081}],
    )
    rosbridge = Node(
        package="rosbridge_server",
        executable="rosbridge_websocket",
        parameters=[{"address": "127.0.0.1", "port": 9091 if replay else 9090}],
    )
    panel_server = ExecuteProcess(
        cmd=["python3", "-m", "tewatashi_task.panel_server", "--port", panel_port,
             "--bind", "127.0.0.1", "--directory", os.path.join(task, "web")],
    )
    browser = TimerAction(
        period=6.0,
        actions=[ExecuteProcess(
            cmd=["xdg-open", ["http://127.0.0.1:", panel_port]],
            condition=IfCondition(LaunchConfiguration("open_browser")),
        )],
    )

    return [viewer, video, rosbridge, panel_server, browser]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("panel_port", default_value="8080"),
        DeclareLaunchArgument("panel_replay", default_value="false"),
        DeclareLaunchArgument("open_browser", default_value="true"),
        OpaqueFunction(function=nodes),
    ])

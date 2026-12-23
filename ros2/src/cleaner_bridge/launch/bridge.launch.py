"""Start the cleaner bridge and, optionally, rosbridge for the web console.

    ros2 launch cleaner_bridge bridge.launch.py              # bridge + rosbridge on ws://localhost:9090
    ros2 launch cleaner_bridge bridge.launch.py rosbridge:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rosbridge", default_value="true"),
        DeclareLaunchArgument("listen_port", default_value="8770"),
        Node(package="cleaner_bridge", executable="bridge", name="cleaner_bridge", output="screen",
             parameters=[{"listen_port": LaunchConfiguration("listen_port")}]),
        Node(package="rosbridge_server", executable="rosbridge_websocket", name="rosbridge_websocket",
             output="screen", parameters=[{"port": 9090, "address": "127.0.0.1"}],
             condition=IfCondition(LaunchConfiguration("rosbridge"))),
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as C
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("mode", default_value="auto"),         # auto|explore|prior
        DeclareLaunchArgument("prior_file", default_value="~/c05/bottles_prior.json"),
        DeclareLaunchArgument("start", default_value="left"),        # left|right
        DeclareLaunchArgument("pose_topic", default_value="/odom"),
        DeclareLaunchArgument("pose_in_field", default_value="false"),
        DeclareLaunchArgument("detections_topic", default_value="/c05/detections"),
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"),
    ]
    node = Node(package="c05_planner", executable="planner", output="screen",
                parameters=[{k: C(k) for k in ("mode", "prior_file", "start", "pose_topic",
                                                "detections_topic", "cmd_vel_topic")}
                            | {"pose_in_field": C("pose_in_field")}])
    return LaunchDescription(args + [node])

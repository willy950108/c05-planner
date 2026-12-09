"""Start AFTER the team's base, camera, vision, IR node and Guard are up,
and INSTEAD of their c05_motion node (both provide /c05/start)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as C
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as PV

STR = ("mode", "prior_file", "start", "field_file")
NUM = {"v_max": "0.18", "w_max": "0.42"}
BOOL = {"ir_safe": "true", "forward_only": "true"}


def generate_launch_description():
    args = [DeclareLaunchArgument("mode", default_value="auto"),
            DeclareLaunchArgument("prior_file", default_value="~/c05/bottles_prior.json"),
            DeclareLaunchArgument("start", default_value="left"),
            DeclareLaunchArgument("field_file", default_value="")]
    args += [DeclareLaunchArgument(k, default_value=v) for k, v in {**NUM, **BOOL}.items()]
    params = {k: C(k) for k in STR}
    params.update({k: PV(C(k), value_type=float) for k in NUM})
    params.update({k: PV(C(k), value_type=bool) for k in BOOL})
    return LaunchDescription(args + [Node(package="c05_planner", executable="planner",
                                          output="screen", parameters=[params])])

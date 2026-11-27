"""robot_debug_viz on whatever is being published (live robot, sim, a bag played elsewhere).

  ros2 launch robot_debug_viz viz.launch.py preset:=<preset.yaml> [use_sim_time:=true|false]

preset: a path, or a name in this package's config/ (default). Robots' presets live in their
packages: share/<package>/config/viz/ of lio_mapping and factor_graph_state_estimation.
use_sim_time: auto (default) follows the graph: sim time while /clock has a publisher.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    params = {
        "preset": arg("preset"),
        "time_jump_cleanup": arg("time_jump_cleanup").lower() in ("true", "1"),
        "time_jump": float(arg("time_jump")),
        "time_jump_confirm": float(arg("time_jump_confirm")),
    }
    if arg("use_sim_time").lower() != "auto":
        params["use_sim_time"] = arg("use_sim_time").lower() in ("true", "1")
    for name in ("fixed_frame", "follow_frame"):
        if arg(name):
            params[name] = arg(name)
    return [
        Node(
            package="robot_debug_viz",
            executable="robot_debug_viz",
            name="robot_debug_viz",
            output="screen",
            parameters=[params],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("preset", default_value="default", description="Preset path or name"),
            DeclareLaunchArgument(
                "use_sim_time", default_value="auto", description="true, false, or auto: sim time while /clock is published"
            ),
            DeclareLaunchArgument(
                "time_jump_cleanup",
                default_value="true",
                description="Stamps going back (a log replayed again) clear TF and the displays' data",
            ),
            DeclareLaunchArgument(
                "time_jump", default_value="5.0", description="Seconds the stamps must go back for time_jump_cleanup"
            ),
            DeclareLaunchArgument(
                "time_jump_confirm",
                default_value="1.0",
                description="Wall seconds the earlier timeline must last before time_jump_cleanup",
            ),
            DeclareLaunchArgument("fixed_frame", default_value="", description="Fixed frame (default: the preset's)"),
            DeclareLaunchArgument("follow_frame", default_value="", description="Followed frame (default: the preset's)"),
            OpaqueFunction(function=_setup),
        ]
    )

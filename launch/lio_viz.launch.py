"""lio_viz on its own, on whatever is being published (live robot, sim, a bag played elsewhere).

  ros2 launch lio_mapping_gui lio_viz.launch.py preset:=localization
  ros2 launch lio_mapping_gui lio_viz.launch.py preset:=odom use_sim_time:=true
  ros2 launch lio_mapping_gui lio_viz.launch.py preset:=map_view map_dir:=~/maps/site

map_dir only centres the view on a saved map or session; its topics come from whatever publishes
them (map_view.launch.py of lio_mapping publishes a saved map).
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _view_on_map(map_dir):
    """View parameters centred on a saved map or session (lio_mapping's map_rviz_view)."""
    sys.path.insert(0, os.path.join(get_package_share_directory("lio_mapping"), "launch"))
    from map_rviz_view import map_centre

    # The output directory of lio_mapping's map_bag.sh holds the map in map/.
    if os.path.isfile(os.path.join(map_dir, "map", "poses.csv")):
        map_dir = os.path.join(map_dir, "map")
    centre = map_centre(map_dir)
    if centre is None:
        raise FileNotFoundError(f"map_dir:=<map or session> has no poses: '{map_dir}'")
    return {
        "view_focal": [float(v) for v in centre[0]],
        "view_distance": float(centre[1]),
        "follow_frame": "",
    }


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    params = {
        "preset": arg("preset"),
        "use_sim_time": arg("use_sim_time").lower() in ("true", "1"),
        "time_jump_cleanup": arg("time_jump_cleanup").lower() in ("true", "1"),
        "time_jump": float(arg("time_jump")),
        "time_jump_confirm": float(arg("time_jump_confirm")),
    }
    if arg("map_dir"):
        params.update(_view_on_map(os.path.abspath(os.path.expanduser(arg("map_dir")))))
    for name in ("fixed_frame", "follow_frame"):
        if arg(name):
            params[name] = arg(name)
    return [
        Node(
            package="lio_mapping_gui",
            executable="lio_viz",
            name="lio_viz",
            output="screen",
            parameters=[params],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "preset",
                default_value="odom",
                description="odom, localization, map_view, or a preset file path",
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value="false", description="Run on /clock"
            ),
            DeclareLaunchArgument(
                "time_jump_cleanup",
                default_value="true",
                description="Stamps going back (a log replayed again) clear TF and the displays' data",
            ),
            DeclareLaunchArgument(
                "time_jump",
                default_value="5.0",
                description="Seconds the stamps must go back for time_jump_cleanup",
            ),
            DeclareLaunchArgument(
                "time_jump_confirm",
                default_value="1.0",
                description="Wall seconds the earlier timeline must last before time_jump_cleanup",
            ),
            DeclareLaunchArgument(
                "fixed_frame", default_value="", description="Fixed frame (default: the preset's)"
            ),
            DeclareLaunchArgument(
                "map_dir",
                default_value="",
                description="Saved map or session to centre the view on (empty: the preset's view)",
            ),
            DeclareLaunchArgument(
                "follow_frame",
                default_value="",
                description="Frame the view follows (default: the preset's)",
            ),
            OpaqueFunction(function=_setup),
        ]
    )

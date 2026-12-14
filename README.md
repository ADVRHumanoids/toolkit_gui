# toolkit_gui

A Dear ImGui debug viewer for robot software, RViz-like and lighter: clouds, paths, odometry
with covariance ellipsoids, elevation maps, markers, TF and the robot model in 3D, and time-series
plots of any topic's numeric fields. Presets (YAML) list the displays, as an `.rviz` file does.
Built only when imgui, with its GLFW and OpenGL3 backends, is installed (`libimgui-dev`).

`lio_mapping` and `factor_graph_se` depend on it and keep their presets in
`share/<package>/config/viz/`. Its own presets (`config/`): `default` (grid and TF), `navigation`
(Nav2: costmaps, plans, elevation map, lidar, odometry, the 2D Goal Pose tool) and
`elevation_mapping` (robot model, the elevation map's `inpaint` layer, the registered cloud).

```bash
ros2 launch toolkit_gui viz.launch.py preset:=<preset.yaml>
```

Mouse: left orbits, middle (or shift + left) pans, right and wheel zoom; F resets the view, H hides
the displays panel, P the plots, space pauses the plots. Over the plots the wheel scrolls them;
Ctrl + wheel zooms one (paused: the time axis too). G arms the 2D Goal Pose tool (`SetGoal`).
F11 (or "fullscreen" in the panel) shows the 3D view alone, fullscreen; Esc leaves (with the goal
tool armed, Esc first disarms it).

"+ add display", at the bottom of the displays panel, adds one as RViz's Add does: by topic
(double click one of the graph's topics a display can show; its QoS follows the publishers) or by
display type (name, topic). The "x remove" button inside a display's settings (or its right-click
menu) removes it. Added and removed displays last until the viewer exits: presets are not written.

## Parameters

| Parameter | Type | Default | Description |
|---|---|---|---|
| `preset` | string | `default` | A preset file path, or a name in `config/`. |
| `use_sim_time` | bool | unset | Unset: follows the ROS graph, sim time while `/clock` has a publisher (checked each second). Set: fixed. `viz.launch.py`: `auto` (default), `true` or `false`. |
| `fixed_frame` | string | preset's | Frame everything is drawn in. |
| `follow_frame` | string | preset's | The view follows this frame (empty: fixed view). |
| `view_focal` | double[3] | preset's | View focal point in the fixed frame. |
| `view_distance` | double | preset's | View distance (m). |
| `enable.<display>` | bool | preset's | Shows or hides a display, e.g. `enable.ElevationMap`. |
| `topic.<display>` | string | preset's | A display's topic, e.g. `topic.LidarRaw`. |
| `screenshot` | string | "" | Writes the window as a `.ppm` after `screenshot_after` s, then exits. |
| `screenshot_after` | double | `10.0` | Seconds before `screenshot`. |
| `time_jump_cleanup` | bool | `true` | When a log is replayed again, clear the TF buffer and the displays' kept data. Detected from `/clock` going back (use_sim_time), or from stamps going back and staying on the earlier timeline. |
| `time_jump` | double | `5.0` | Seconds the stamps (or `/clock`) must go back. |
| `time_jump_confirm` | double | `1.0` | Wall seconds the earlier timeline must keep arriving before the cleanup. |
| `record_dir` | string | `$HOME` | Where the record button writes `toolkit_gui_<date>_<time>.mp4` (needs `ffmpeg`). |
| `record_fps` | int | `30` | Video frame rate. |
| `record` | bool | `false` | Starts recording at once. |

## Displays (preset `type`)

`Grid`, `TF`, `RobotModel` (URDF on a topic, meshes via `package://`), `PointCloud2`, `Path`,
`Odometry`, `GridMap`, `Map`, `Marker`, `MarkerArray`, `Plot`, and the `SetGoal` tool. Every display takes `name`, `enabled` and,
when it subscribes, `topic` and `qos` (`reliability`, `durability`, `depth`). Colours are
`[r, g, b]` in 0-255. `PointCloud2`'s `style`: `points` (`pixels`), `flat_squares`, `boxes` or
`spheres` (`size` in metres).

### Odometry

RViz's (`keep`, `shape: arrow | axes`, sizes, `position_tolerance`, `angle_tolerance`), plus:

| Key | Draws |
|---|---|
| `covariance: {sigmas, color, alpha, orientation}` | the position covariance as an ellipsoid (k σ, its principal axes) and, with `orientation`, the yaw's as a ±k σ fan |
| `trail: {keep, color, line_width_px}` | every received pose as a line |
| `twist: {scale, color, sigmas}` | the body velocity as an arrow (`scale` s of motion) with its covariance ellipsoid at the tip (`sigmas` 0: none) |

A twist-only message (pose `covariance[0] < 0`, ROS's unknown, e.g. a leg or wheel odometry) is
drawn at its `child_frame_id`'s TF pose.

### Map

RViz's: a `nav_msgs/OccupancyGrid` (default QoS transient_local) at its origin, patched by the
`map_msgs/OccupancyGridUpdate` of `update_topic` (Nav2 costmaps publish both). `color_scheme`:
`map` (default), `costmap` (free cells hidden), `raw`; `alpha` (default 0.7); `z_offset` (m) lifts
it over another map; `border: true` outlines its extent in `border_color` (default grey).

### SetGoal

RViz's 2D Goal Pose: G (or its button) arms it, press on the ground (z = 0 of the fixed frame) for
the position, drag for the heading; the release publishes a `geometry_msgs/PoseStamped` in the
fixed frame on `topic` (Nav2: `/goal_pose`). Esc disarms. The last goal stays drawn. Keys: `color`,
`arrow_length` (m).

### Plot

One chart in the Plots window (right; P hides it). All charts share the time axis: the newest
`window` seconds, or drag and zoom while paused. Keys: `height` (px), `history` (s kept, default
300), `y_label`, `series`:

| Series key | |
|---|---|
| `label`, `topic`, `field` | a numeric field by path: `twist.twist.linear.x`, `pose.covariance[35]`, `stance[2]`, `force[0].z` |
| `type` | `pkg/msg/Type`; default: from the ROS graph once the topic appears |
| `sigma` / `std` | a band of ±`sigmas` (default 1) times √(variance field) / the standard deviation field |
| `scale`, `offset` | y = value · scale + offset |
| `transform` | `sqrt`, `deg`, or `yaw` (the field is a quaternion) |
| `when` | only samples where this field is non-zero (`!field`: zero) |
| `style` | `line` (default), `scatter`, `stairs` |
| `max_rate` | Hz, default 200 |
| `constant` | a horizontal line at this value (a bound), no topic |
| `color` | default: ImPlot's Deep colormap in order |

Fields are read from the serialized messages through the introspection type support: any message
type installed works, and the viewer depends on no message package. Time is the message's header
stamp, else its receive time.

## Third party

`third_party/implot`: ImPlot v0.16 (MIT, Evan Pezent), for imgui 1.90.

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
`Odometry`, `GridMap`, `Map`, `Marker`, `MarkerArray`, `Image`, `CompressedImage`, `AugmentedReality`, `Plot`, and the `SetGoal` tool. Every display takes `name`, `enabled` and,
when it subscribes, `topic` and `qos` (`reliability`, `durability`, `depth`). In the panel, a topic
is typed (Enter applies it) or picked from the arrow's list of the graph's topics of the display's
message types. Colours are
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

### Image, CompressedImage

A `sensor_msgs/Image` or `sensor_msgs/CompressedImage` in its own pane, which keeps the image's
aspect ratio. Image encodings: `rgb8`, `rgba8`, `bgr8` (`8UC3`), `bgra8` (`8UC4`), `mono8`
(`8UC1`), `mono16` (`16UC1`, depth in mm) and `32FC1` (depth in m). CompressedImage: JPEG and PNG
(image_transport's `compressed`, 16-bit PNG included) and `compressedDepth` (PNG; not RVL).
One-channel 16-bit and float values are grey from `min` (black) to `max` (white), the image's own
range with `autoscale` (default true). The default QoS is best effort, which also takes reliable
publishers.

A pane floats over the 3D view, or is tiled around it as in a tiling window manager. Drag a pane
(by its title bar): a blue preview shows where a drop tiles it.
- Near a corner of the view: in that corner, over the view (corners stack away from the corner).
- Near a side of the view (its outer fifth), or in a side's unused (grey) area: last on that side.
- Over a tiled pane: before or after it (the half under the mouse).
- In the middle of the view: it floats.

Dragging a tiled pane floats it again. The right-click menu, the `tile` setting and
`tile: left | right | top | bottom | top-left | top-right | bottom-left | bottom-right` in presets do
the same. Left and right columns take the full height, top and bottom bands go between them, and the
3D view takes what is left. A pane tiled on a side fills it: the side's filling panes share the
length the others leave. Resize a tiled pane as any window: across its side it sets the side's
thickness (a column is as wide as its widest pane, a band as tall as its tallest); along its side
it keeps that length from then on (tile it again to fill). What the panes leave is grey. Panes too
long together for their side shrink to fit. Floating panes stay above
tiled ones.
`width`: the pane's first width in pixels (400).

### AugmentedReality

Point clouds projected onto a camera image, in an image pane (tiled or floating, as Image). The
image is a `sensor_msgs/Image`, or a `CompressedImage` when the topic ends in `/compressed` (or
`compressed: true`). Intrinsics and distortion (`plumb_bob`, `rational_polynomial`,
`equidistant`) come from `camera_info` (default: `<image namespace>/camera_info`), scaled to the
decoded image. `rectified: true` uses CameraInfo's P without distortion (an `image_rect` topic).
Each cloud of `clouds` (a list of PointCloud2 topics, editable in the panel) goes through TF in
the fixed frame: the camera at the image's stamp, the cloud at its own; the latest TF when one at
the stamp is missing.

| Key | Default | |
|---|---|---|
| `style` | `points` | `points`, or `lines`: each scan line joined, broken at jumps in depth. Lines come from the cloud's `ring` field, else its rows (organized clouds) |
| `color` | `depth` | `depth` (turbo), `intensity` (inferno, the `channel` field, default `intensity`), `height` (viridis, z in the fixed frame) or `flat` (`flat_color`) |
| `color_autoscale`, `color_min`, `color_max` | `true`, 0, 10 | colour range: the visible points' own, or fixed |
| `size` | 3 | dot size or line width, in screen pixels |
| `size_by_distance` | `false` | dots at `size` at 3 m, bigger nearer |
| `alpha` | 1 | |
| `show_occluded` | `false` | draw points the camera cannot see, dimmed |
| `occlusion_window` | 7 | pixels: a point is occluded if points nearer by over 5 % lie both above and below it within this window. Larger hides more behind sparse scan lines, and bleeds at silhouettes |
| `calibration` | `false` | calibration check: the image's edges, with the clouds' depth edges in magenta. With the right extrinsics they coincide |
| `wipe` | `false` | plain image left of a split, overlay right; drag over the image to move it |
| `colored_cloud` | `false` | the clouds in the 3D view, each point with the image's colour where the camera sees it (one-channel images: their grey) |
| `colored_cloud_unseen` | `true` | the other points (out of the view, occluded) in grey; `false`: not drawn |
| `colored_cloud_size` | 3 | 3D point size, in pixels |

The overlay is drawn on the CPU at the pane's size, again on each image, cloud, CameraInfo, setting
or pane size change.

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

# AGENTS.md: toolkit_gui

Dear ImGui debug viewer (RViz-like 3D displays and ImPlot time-series plots). Its own repo; `lio_mapping`
and `factor_graph_se` depend on it and keep their robots' presets. User docs:
`README.md`.

## Layout

| Change | Where |
|---|---|
| Window, panels, render loop, Plots window | `src/main.cpp` |
| Preset loading | `src/config.cpp` |
| "+ add display" popup (display types per message type) | `src/add_display.cpp` |
| GL primitives (arrows, ellipsoids, meshes, lines) | `src/scene.cpp` |
| Display base, Grid, TF, Path, Odometry (covariance, trail, twist) | `src/displays/basic.cpp` |
| Covariance ellipsoids | `src/displays/covariance.hpp` |
| Plot display, shared timeline | `src/displays/plot.cpp` |
| Fields of any message by path (introspection) | `src/field.cpp` |
| Clouds, grid maps, occupancy maps, markers, robot model, images | `src/displays/*.cpp` |
| 2D Goal Pose tool (a display that takes the left mouse button) | `src/displays/set_goal.cpp` |
| Image and CompressedImage panes (`ImageDisplay` in `image.hpp`: decode, pane, hooks to draw over) | `src/displays/image.cpp` |
| Clouds projected onto an image (AugmentedReality, an `ImageDisplay`) | `src/displays/augmented_reality.cpp` |
| Panes tiled around the 3D view (columns, bands, corners, drop targets); the view's rectangle | `src/tiling.cpp` |
| ImPlot (vendored, do not edit) | `third_party/implot` |
| stb_image, JPEG/PNG of CompressedImage (vendored, do not edit) | `third_party/stb` |

## Conventions

- The viewer MUST NOT depend on robot message packages: plots read fields by path through the
  introspection type support.
- GL objects are created, used and destroyed on the render thread only; subscription callbacks
  hand data over under the display's mutex.
- Robot-specific presets MUST live in the robot's package (`config/viz/`), not here; presets
  here (`default`, `navigation`, `elevation_mapping`) MUST NOT name a robot.
- Covariances follow ROS: pose position in the header frame, twist in the child frame; a negative
  `covariance[0]` means unknown.
- The build MUST stay free of warnings (ImPlot's and stb_image's sources are compiled
  with `-w`).

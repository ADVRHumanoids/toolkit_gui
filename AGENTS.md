# AGENTS.md: robot_debug_viz

Dear ImGui debug viewer (RViz-like 3D displays and ImPlot time-series plots). A git submodule of
`lio_mapping` and `factor_graph_state_estimation`; robots' presets live in those packages. User docs:
`README.md`.

## Layout

| Change | Where |
|---|---|
| Window, panels, render loop, Plots window | `src/main.cpp` |
| Preset loading | `src/config.cpp` |
| GL primitives (arrows, ellipsoids, meshes, lines) | `src/scene.cpp` |
| Display base, Grid, TF, Path, Odometry (covariance, trail, twist) | `src/displays/basic.cpp` |
| Covariance ellipsoids | `src/displays/covariance.hpp` |
| Plot display, shared timeline | `src/displays/plot.cpp` |
| Fields of any message by path (introspection) | `src/field.cpp` |
| Clouds, grid maps, markers, robot model | `src/displays/*.cpp` |
| ImPlot (vendored, do not edit) | `third_party/implot` |

## Conventions

- The viewer MUST NOT depend on robot message packages: plots read fields by path through the
  introspection type support.
- GL objects are created, used and destroyed on the render thread only; subscription callbacks
  hand data over under the display's mutex.
- Robot-specific presets MUST live in the robot's package (`config/viz/`), not here.
- Covariances follow ROS: pose position in the header frame, twist in the child frame; a negative
  `covariance[0]` means unknown.
- The build MUST stay free of warnings (ImPlot's sources are compiled with `-w`).

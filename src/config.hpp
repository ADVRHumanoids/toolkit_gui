#pragma once

#include "scene.hpp"

#include <yaml-cpp/yaml.h>

#include <string>
#include <vector>

namespace toolkit_gui {

// A layout like an .rviz file: global options, view, displays (config/*.yaml).
struct Preset
{
    std::string fixed_frame = "map";
    Rgba background{ 48 / 255.0f, 48 / 255.0f, 48 / 255.0f, 1.0f };
    // View: orbit around focal (target: follow the frame's position), or follow (position and yaw).
    std::string view_type = "orbit";
    std::string view_target;
    Camera camera;
    std::vector<YAML::Node> displays;
};

// A bare name is config/<name>.yaml of this package.
std::string presetPath(const std::string& name_or_path);
Preset loadPreset(const std::string& path);

// [r, g, b] in 0-255.
Rgba toRgba(const YAML::Node& node, const Rgba& fallback);

template <class T>
T get(const YAML::Node& node, const char* key, const T& fallback)
{
    return node[key] ? node[key].as<T>() : fallback;
}

} // namespace toolkit_gui

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include <optional>
#include <string>
#include <vector>

namespace toolkit_gui {

// RViz's "Add": a button opening a popup that picks a display by type or by a topic of the ROS
// graph. Returns the config of the display to add (a unique name among names). Render thread.
std::optional<YAML::Node> addDisplayButton(rclcpp::Node& node, const std::vector<std::string>& names);
float addDisplayButtonHeight();

} // namespace toolkit_gui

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
// The message types a display type takes (empty: any, e.g. Plot).
std::vector<std::string> msgTypesOf(const std::string& display_type);
// An arrow button listing the graph's topics of these message types (any if empty), after an
// input field; a pick is written to buf. True: a topic was picked. Render thread.
bool topicCombo(const char* id, rclcpp::Node& node, const std::vector<std::string>& msg_types, char* buf, std::size_t size);

} // namespace toolkit_gui

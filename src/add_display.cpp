#include "add_display.hpp"

#include <imgui.h>

#include <algorithm>
#include <cstdio>
#include <map>

namespace toolkit_gui {

namespace {

struct DisplayType
{
    const char* type;
    const char* msg; // nullptr: no topic
    const char* default_topic;
};

// Types a display can be added as (Plot needs field paths: presets only).
constexpr DisplayType kTypes[] = {
    { "Grid", nullptr, "" },
    { "TF", nullptr, "" },
    { "RobotModel", "std_msgs/msg/String", "/robot_description" },
    { "PointCloud2", "sensor_msgs/msg/PointCloud2", "" },
    { "Path", "nav_msgs/msg/Path", "" },
    { "Odometry", "nav_msgs/msg/Odometry", "" },
    { "GridMap", "grid_map_msgs/msg/GridMap", "" },
    { "Map", "nav_msgs/msg/OccupancyGrid", "/map" },
    { "Marker", "visualization_msgs/msg/Marker", "" },
    { "MarkerArray", "visualization_msgs/msg/MarkerArray", "" },
    { "SetGoal", "geometry_msgs/msg/PoseStamped", "/goal_pose" },
    { "Image", "sensor_msgs/msg/Image", "" },
    { "CompressedImage", "sensor_msgs/msg/CompressedImage", "" },
    { "AugmentedReality", "sensor_msgs/msg/Image", "" },
};

const DisplayType* typeOfMsg(const std::string& msg, const std::string& topic)
{
    for (const auto& t : kTypes) {
        // Any String is not a robot description.
        if (t.msg && msg == t.msg && (msg != "std_msgs/msg/String" || topic.find("robot_description") != std::string::npos)) {
            return &t;
        }
    }
    return nullptr;
}

std::string uniqueName(const std::string& base, const std::vector<std::string>& names)
{
    auto taken = [&](const std::string& n) { return std::find(names.begin(), names.end(), n) != names.end(); };
    std::string name = base;
    for (int k = 2; taken(name); ++k) {
        name = base + " " + std::to_string(k);
    }
    return name;
}

// Display name from a topic: its last two segments (/planner/local/plan -> local/plan).
std::string nameOfTopic(const std::string& topic)
{
    const auto last = topic.find_last_of('/');
    const auto prev = last == std::string::npos || last == 0 ? std::string::npos : topic.find_last_of('/', last - 1);
    return prev == std::string::npos ? topic.substr(last == std::string::npos ? 0 : last + 1) : topic.substr(prev + 1);
}

// QoS that matches the topic's publishers: best effort if one is, transient local if all are.
void matchQos(rclcpp::Node& node, const std::string& topic, YAML::Node& cfg)
{
    const auto pubs = node.get_publishers_info_by_topic(topic);
    if (pubs.empty()) {
        return;
    }
    bool best_effort = false, transient = true;
    for (const auto& p : pubs) {
        best_effort |= p.qos_profile().reliability() == rclcpp::ReliabilityPolicy::BestEffort;
        transient &= p.qos_profile().durability() == rclcpp::DurabilityPolicy::TransientLocal;
    }
    cfg["qos"]["reliability"] = best_effort ? "best_effort" : "reliable";
    cfg["qos"]["durability"] = transient ? "transient_local" : "volatile";
    cfg["qos"]["depth"] = 5;
}

struct State
{
    std::map<std::string, std::string> topics; // topic -> its first type
    int type = 0;
    char name[128] = {};
    char topic[256] = {};
    char filter[128] = {};
};

void refresh(rclcpp::Node& node, State& s)
{
    s.topics.clear();
    for (const auto& [topic, types] : node.get_topic_names_and_types()) {
        if (!types.empty()) {
            s.topics[topic] = types.front();
        }
    }
}

YAML::Node config(rclcpp::Node& node,
                  const DisplayType& t,
                  const std::string& name,
                  const std::string& topic,
                  const std::map<std::string, std::string>& topics)
{
    YAML::Node cfg;
    cfg["name"] = name;
    cfg["type"] = t.type;
    if (t.msg) {
        cfg["topic"] = topic;
        if (std::string(t.type) != "SetGoal") {
            matchQos(node, topic, cfg);
        }
    }
    if (std::string(t.type) == "Map") {
        if (topics.count(topic + "_updates")) {
            cfg["update_topic"] = topic + "_updates";
        }
        if (topic.find("costmap") != std::string::npos) {
            cfg["color_scheme"] = "costmap";
        }
    }
    return cfg;
}

} // namespace

std::vector<std::string> msgTypesOf(const std::string& display_type)
{
    if (display_type == "AugmentedReality") {
        return { "sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage" };
    }
    for (const auto& t : kTypes) {
        if (display_type == t.type && t.msg) {
            return { t.msg };
        }
    }
    return {};
}

bool topicCombo(const char* id, rclcpp::Node& node, const std::vector<std::string>& msg_types, char* buf, std::size_t size)
{
    bool picked = false;
    if (ImGui::BeginCombo(id, "", ImGuiComboFlags_NoPreview | ImGuiComboFlags_HeightLarge)) {
        // Read while open: the graph changes.
        bool any = false;
        for (const auto& [topic, types] : node.get_topic_names_and_types()) {
            const bool ok = msg_types.empty() || std::any_of(types.begin(), types.end(), [&](const std::string& t) {
                                return std::find(msg_types.begin(), msg_types.end(), t) != msg_types.end();
                            });
            if (!ok) {
                continue;
            }
            any = true;
            if (ImGui::Selectable(topic.c_str(), topic == buf)) {
                std::snprintf(buf, size, "%s", topic.c_str());
                picked = true;
            }
        }
        if (!any) {
            ImGui::TextDisabled("no topic of this type");
        }
        ImGui::EndCombo();
    }
    return picked;
}

float addDisplayButtonHeight()
{
    return 1.4f * ImGui::GetFrameHeight();
}

std::optional<YAML::Node> addDisplayButton(rclcpp::Node& node, const std::vector<std::string>& names)
{
    static State s;
    std::optional<YAML::Node> out;
    // Green, the panel's width.
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.55f, 0.2f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.2f, 0.68f, 0.25f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.1f, 0.45f, 0.15f, 1.0f));
    const bool clicked = ImGui::Button("+ add display", ImVec2(-FLT_MIN, addDisplayButtonHeight()));
    ImGui::PopStyleColor(3);
    if (clicked) {
        refresh(node, s);
        s.filter[0] = '\0';
        ImGui::OpenPopup("Add display");
    }
    ImGui::SetNextWindowSize(ImVec2(560, 420), ImGuiCond_Appearing);
    if (!ImGui::BeginPopupModal("Add display", nullptr)) {
        return out;
    }
    if (ImGui::BeginTabBar("by")) {
        if (ImGui::BeginTabItem("By topic")) {
            ImGui::InputTextWithHint("##filter", "filter", s.filter, sizeof(s.filter));
            ImGui::SameLine();
            if (ImGui::Button("refresh")) {
                refresh(node, s);
            }
            ImGui::BeginChild("topics", ImVec2(0, -ImGui::GetFrameHeightWithSpacing()), true);
            for (const auto& [topic, msg] : s.topics) {
                const DisplayType* t = typeOfMsg(msg, topic);
                if (!t || topic.find(s.filter) == std::string::npos) {
                    continue;
                }
                ImGui::PushID(topic.c_str());
                if (ImGui::Selectable(topic.c_str(), false, ImGuiSelectableFlags_AllowDoubleClick) &&
                    ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
                    out = config(node, *t, uniqueName(nameOfTopic(topic), names), topic, s.topics);
                }
                ImGui::SameLine(ImGui::GetContentRegionAvail().x * 0.65f);
                ImGui::TextDisabled("%s (%s)", t->type, msg.c_str());
                ImGui::PopID();
            }
            ImGui::EndChild();
            ImGui::TextDisabled("Double click a topic. Only topics a display can show are listed.");
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("By display type")) {
            const DisplayType& t = kTypes[s.type];
            if (ImGui::BeginCombo("type", t.type)) {
                for (int k = 0; k < static_cast<int>(std::size(kTypes)); ++k) {
                    if (ImGui::Selectable(kTypes[k].type, k == s.type)) {
                        s.type = k;
                        std::snprintf(s.name, sizeof(s.name), "%s", uniqueName(kTypes[k].type, names).c_str());
                        std::snprintf(s.topic, sizeof(s.topic), "%s", kTypes[k].default_topic);
                    }
                }
                ImGui::EndCombo();
            }
            if (!s.name[0]) {
                std::snprintf(s.name, sizeof(s.name), "%s", uniqueName(t.type, names).c_str());
            }
            ImGui::InputText("name", s.name, sizeof(s.name));
            if (t.msg) {
                ImGui::InputText("topic", s.topic, sizeof(s.topic));
                ImGui::SameLine();
                if (ImGui::BeginCombo("##topics", "", ImGuiComboFlags_NoPreview)) {
                    for (const auto& [topic, msg] : s.topics) {
                        if (msg == t.msg && ImGui::Selectable(topic.c_str(), topic == s.topic)) {
                            std::snprintf(s.topic, sizeof(s.topic), "%s", topic.c_str());
                        }
                    }
                    ImGui::EndCombo();
                }
                ImGui::TextDisabled("%s", t.msg);
            }
            const bool ok = s.name[0] && (!t.msg || s.topic[0]);
            ImGui::BeginDisabled(!ok);
            if (ImGui::Button("add")) {
                out = config(node, t, uniqueName(s.name, names), s.topic, s.topics);
                s.name[0] = '\0';
            }
            ImGui::EndDisabled();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
    if (out || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine(ImGui::GetWindowWidth() - 70);
    if (ImGui::Button("close")) {
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
    return out;
}

} // namespace toolkit_gui

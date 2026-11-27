#include "config.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace toolkit_gui {

std::string presetPath(const std::string& name_or_path)
{
    if (name_or_path.find('/') != std::string::npos ||
        (name_or_path.size() > 5 && name_or_path.substr(name_or_path.size() - 5) == ".yaml")) {
        return name_or_path;
    }
    return ament_index_cpp::get_package_share_directory("toolkit_gui") + "/config/" +
           name_or_path + ".yaml";
}

Rgba toRgba(const YAML::Node& node, const Rgba& fallback)
{
    if (!node || !node.IsSequence() || node.size() < 3) {
        return fallback;
    }
    return { node[0].as<float>() / 255.0f, node[1].as<float>() / 255.0f,
             node[2].as<float>() / 255.0f, fallback.a };
}

Preset loadPreset(const std::string& path)
{
    const YAML::Node root = YAML::LoadFile(path);
    Preset p;
    p.fixed_frame = get<std::string>(root, "fixed_frame", p.fixed_frame);
    p.background = toRgba(root["background"], p.background);
    if (const auto view = root["view"]) {
        p.view_type = get<std::string>(view, "type", p.view_type);
        p.view_target = get<std::string>(view, "target", "");
        p.camera.distance = get<float>(view, "distance", p.camera.distance);
        p.camera.yaw = get<float>(view, "yaw", p.camera.yaw);
        p.camera.pitch = get<float>(view, "pitch", p.camera.pitch);
        if (const auto f = view["focal"]; f && f.size() == 3) {
            p.camera.focal = Vec3(f[0].as<float>(), f[1].as<float>(), f[2].as<float>());
        }
    }
    for (const auto& d : root["displays"]) {
        p.displays.push_back(YAML::Clone(d));
    }
    return p;
}

} // namespace toolkit_gui

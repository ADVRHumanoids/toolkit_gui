#include "tf_cache.hpp"

#include <tf2/exceptions.h>

#include <algorithm>

namespace lio_viz {

TfCache::TfCache(const rclcpp::Node::SharedPtr& node)
  : buffer_(std::make_shared<tf2_ros::Buffer>(node->get_clock(), tf2::durationFromSec(120.0)))
  , listener_(std::make_shared<tf2_ros::TransformListener>(*buffer_, node, true))
{
}

std::optional<Iso> TfCache::lookup(const std::string& fixed,
                                   const std::string& frame,
                                   const rclcpp::Time& stamp,
                                   bool latest) const
{
    std::string source = frame;
    if (!source.empty() && source.front() == '/') {
        source.erase(0, 1);
    }
    if (source.empty() || source == fixed) {
        return Iso::Identity();
    }
    try {
        const tf2::TimePoint time = latest || stamp.nanoseconds() == 0
                                      ? tf2::TimePointZero
                                      : tf2::TimePoint(std::chrono::nanoseconds(stamp.nanoseconds()));
        const auto t = buffer_->lookupTransform(fixed, source, time).transform;
        Iso out = Iso::Identity();
        out.translate(Vec3(t.translation.x, t.translation.y, t.translation.z));
        out.rotate(Eigen::Quaternionf(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z));
        return out;
    } catch (const tf2::TransformException&) {
        return std::nullopt;
    }
}

std::vector<std::string> TfCache::frames() const
{
    auto names = buffer_->getAllFrameNames();
    std::sort(names.begin(), names.end());
    return names;
}

} // namespace lio_viz

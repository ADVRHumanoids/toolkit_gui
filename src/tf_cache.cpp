#include "tf_cache.hpp"

#include <tf2/exceptions.h>
#include <tf2_ros/qos.hpp>

#include <algorithm>

namespace toolkit_gui {

TfCache::TfCache(const rclcpp::Node::SharedPtr& node, double jump_s, double confirm_s)
  : buffer_(std::make_shared<tf2_ros::Buffer>(node->get_clock(), tf2::durationFromSec(120.0)))
  , listener_(std::make_shared<tf2_ros::TransformListener>(*buffer_, node, true))
{
    if (jump_s <= 0.0) {
        return;
    }
    jump_ = std::make_unique<TimeJumpDetector>(static_cast<std::int64_t>(jump_s * 1e9),
                                               static_cast<std::int64_t>(confirm_s * 1e9));
    jump_sub_ = node->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", tf2_ros::DynamicListenerQoS(),
      [this, logger = node->get_logger()](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
          for (const auto& t : msg->transforms) {
              if (jump_->update(rclcpp::Time(t.header.stamp).nanoseconds())) {
                  RCLCPP_INFO(logger, "/tf restarted on an earlier timeline (log replayed again): "
                                      "clearing the TF buffer");
                  buffer_->clear();
              }
          }
      });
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

bool TfCache::olderThanLatest(const std::string& fixed,
                              const std::string& frame,
                              const rclcpp::Time& stamp) const
{
    try {
        std::string source = frame;
        if (!source.empty() && source.front() == '/') {
            source.erase(0, 1);
        }
        const auto latest = buffer_->lookupTransform(fixed, source, tf2::TimePointZero).header.stamp;
        return stamp < rclcpp::Time(latest, stamp.get_clock_type());
    } catch (const tf2::TransformException&) {
        return false;
    }
}

std::vector<std::string> TfCache::frames() const
{
    auto names = buffer_->getAllFrameNames();
    std::sort(names.begin(), names.end());
    return names;
}

} // namespace toolkit_gui

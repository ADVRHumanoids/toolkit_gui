#pragma once

#include "scene.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace lio_viz {

class TfCache
{
  public:
    explicit TfCache(const rclcpp::Node::SharedPtr& node);

    // fixed <- frame at stamp; the latest transform with latest (or a zero stamp).
    std::optional<Iso> lookup(const std::string& fixed,
                              const std::string& frame,
                              const rclcpp::Time& stamp,
                              bool latest = false) const;
    std::vector<std::string> frames() const;

  private:
    std::shared_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    // /tf going back in time (a log replayed again, on any clock): the buffer is cleared, else
    // "latest" lookups keep returning the end of the previous replay.
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr jump_sub_;
    std::atomic<std::int64_t> newest_ns_{ 0 };
};

} // namespace lio_viz

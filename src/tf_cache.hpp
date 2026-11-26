#pragma once

#include "scene.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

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
};

} // namespace lio_viz

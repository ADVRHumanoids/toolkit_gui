#pragma once

#include "scene.hpp"
#include "time_jump.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace toolkit_gui {

class TfCache
{
  public:
    // /tf stamps going back over jump_s, then advancing confirm_s on the new timeline (a log
    // replayed again, TimeJumpDetector), clear the buffer; jump_s 0: never.
    TfCache(const rclcpp::Node::SharedPtr& node, double jump_s, double confirm_s);

    // fixed <- frame at stamp; the latest transform with latest (or a zero stamp).
    std::optional<Iso> lookup(const std::string& fixed,
                              const std::string& frame,
                              const rclcpp::Time& stamp,
                              bool latest = false) const;
    std::vector<std::string> frames() const;
    // Whether stamp is older than the newest fixed <- frame transform (its TF will not come).
    bool olderThanLatest(const std::string& fixed, const std::string& frame, const rclcpp::Time& stamp) const;
    // The buffer was cleared otherwise (tf2_ros on /clock going back): stamps restart from the next.
    void resetJump()
    {
        if (jump_) {
            jump_->reset();
        }
    }

  private:
    std::shared_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    // /tf going back in time (a log replayed again, on any clock): the buffer is cleared, else
    // "latest" lookups keep returning the end of the previous replay.
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr jump_sub_;
    std::unique_ptr<TimeJumpDetector> jump_;
};

} // namespace toolkit_gui

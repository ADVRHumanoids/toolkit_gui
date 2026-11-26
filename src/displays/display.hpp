#pragma once

#include "config.hpp"
#include "scene.hpp"
#include "tf_cache.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace lio_viz {

struct Context
{
    rclcpp::Node::SharedPtr node;
    const TfCache* tf = nullptr;
    std::string fixed_frame;
    // Left click (without drag) in the 3D view this frame, in ImGui display coordinates.
    std::optional<Eigen::Vector2f> click;
};

// Data in a message frame, placed in the fixed frame: at its stamp, or with the latest TF once it
// waited a second for one (RViz drops it instead).
struct Placement
{
    Placement() = default;
    Placement(std::string frame_id, const rclcpp::Time& time)
      : frame(std::move(frame_id))
      , stamp(time)
    {
    }

    std::string frame;
    rclcpp::Time stamp;
    std::chrono::steady_clock::time_point received = std::chrono::steady_clock::now();
    std::string placed_in; // fixed frame of fixed_T_frame; empty: not placed
    Iso fixed_T_frame = Iso::Identity();

    bool place(const Context& ctx);
};

class Display
{
  public:
    explicit Display(const YAML::Node& cfg);
    virtual ~Display() = default;

    const std::string& name() const { return name_; }
    // Subscribes if enabled. Render thread.
    void start(const rclcpp::Node::SharedPtr& node);
    // Common controls (enable, topic, status) and settings(). Render thread.
    void panel(const Context& ctx);
    // Takes received data, uploads and draws it. Render thread, only while enabled.
    virtual void draw(Scene& scene, const Context& ctx) = 0;
    bool enabled() const { return enabled_; }

  protected:
    virtual void subscribe(const rclcpp::Node::SharedPtr& node) { (void)node; }
    // Drops all data. Callbacks MAY run concurrently: lock mutex_.
    virtual void clear() {}
    virtual void settings() {}
    bool hasTopic() const { return has_topic_; }

    // QoS of the config (reliability, durability, depth) over the display's default.
    rclcpp::QoS qos(rclcpp::QoS fallback) const;
    void received() { ++count_, last_ns_ = std::chrono::steady_clock::now().time_since_epoch().count(); }

    YAML::Node cfg_;
    std::string name_;
    std::string topic_;
    bool enabled_ = true;
    bool has_topic_ = true;
    std::string status_; // render thread
    rclcpp::SubscriptionBase::SharedPtr sub_;
    std::mutex mutex_;

  private:
    rclcpp::Node::SharedPtr node_;
    std::atomic<std::uint64_t> count_{ 0 };
    std::atomic<std::int64_t> last_ns_{ 0 };
    char topic_buf_[256] = {};
};

// Display of the config's type (RViz class names: PointCloud2, GridMap, Path, ...).
std::unique_ptr<Display> makeDisplay(const YAML::Node& cfg);
std::unique_ptr<Display> makePointCloud(const YAML::Node& cfg);
std::unique_ptr<Display> makeGridMap(const YAML::Node& cfg);
std::unique_ptr<Display> makeMarkers(const YAML::Node& cfg, bool array);
std::unique_ptr<Display> makeRobotModel(const YAML::Node& cfg);

// ImGui colour edit of an Rgba (alpha excluded).
bool colorEdit(const char* label, Rgba& color);

} // namespace lio_viz

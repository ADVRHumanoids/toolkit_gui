#pragma once

#include "config.hpp"
#include "scene.hpp"
#include "tf_cache.hpp"
#include "tiling.hpp"
#include "time_jump.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace toolkit_gui {

struct Context
{
    rclcpp::Node::SharedPtr node;
    const TfCache* tf = nullptr;
    std::string fixed_frame;
    // Left click (without drag) in the 3D view this frame, in ImGui display coordinates.
    std::optional<Eigen::Vector2f> click;
    Tiling* tiling = nullptr; // panes tiled around the 3D view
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
    // Seconds stamps must go back for a replay restart (all displays; 0: never), and how far the
    // new timeline must advance to confirm it. Set before constructing displays.
    static void setJumpThreshold(double seconds, double confirm_seconds)
    {
        jump_ns_ = static_cast<std::int64_t>(seconds * 1e9);
        confirm_ns_ = static_cast<std::int64_t>(confirm_seconds * 1e9);
    }
    // Drops data kept before a restart, before the next draw (e.g. /clock went back). Any thread.
    void requestRestart()
    {
        jump_.reset();
        restart_ = true;
    }
    // Subscribes if enabled. Render thread.
    void start(const rclcpp::Node::SharedPtr& node);
    // Common controls (enable, topic, status, remove) and settings(); true: remove was clicked.
    // Render thread.
    bool panel(const Context& ctx);
    // Unsubscribes and drops all data, before removal. Render thread.
    void stop()
    {
        sub_.reset();
        clear();
    }
    // Restarts if the stamps went back, then draws. Render thread, only while enabled.
    void render(Scene& scene, const Context& ctx)
    {
        if (restart_.exchange(false)) {
            RCLCPP_INFO(ctx.node->get_logger(), "%s: stamps went back, dropping older data", name_.c_str());
            restart();
        }
        draw(scene, ctx);
    }
    bool enabled() const { return enabled_; }
    // An ImGui overlay (Plot: a chart in the Plots window), drawn in the UI pass. Render thread.
    virtual bool hasOverlay() const { return false; }
    virtual void overlay(const Context& ctx) { (void)ctx; }
    // The left mouse button is the display's (a tool), not the view's. Render thread.
    virtual bool capturesMouse() const { return false; }

  protected:
    // Takes received data, uploads and draws it.
    virtual void draw(Scene& scene, const Context& ctx) = 0;
    // Drops data kept from before the stamps went back. Render thread.
    virtual void restart() {}
    virtual void subscribe(const rclcpp::Node::SharedPtr& node) { (void)node; }
    // Drops all data. Callbacks MAY run concurrently: lock mutex_.
    virtual void clear() {}
    virtual void settings() {}
    bool hasTopic() const { return has_topic_; }
    // A topic input field with a drop-down of the graph's topics of these message types (any if
    // empty). True: entered or picked, in buf.
    bool topicField(const char* label, char* buf, std::size_t size, const std::vector<std::string>& msg_types);

    // QoS of the config (reliability, durability, depth) over the display's default.
    rclcpp::QoS qos(rclcpp::QoS fallback) const;
    // Callback thread: whether this stamp confirms a log replayed again (TimeJumpDetector); then
    // render() calls restart() before the next draw.
    bool wentBack(const rclcpp::Time& stamp);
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
    std::atomic<bool> restart_{ false };
    static inline std::int64_t jump_ns_ = 5'000'000'000;
    static inline std::int64_t confirm_ns_ = 1'000'000'000;
    TimeJumpDetector jump_{ jump_ns_, confirm_ns_ };
    char topic_buf_[256] = {};
};

// Display of the config's type (RViz class names: PointCloud2, GridMap, Path, ...).
std::unique_ptr<Display> makeDisplay(const YAML::Node& cfg);
std::unique_ptr<Display> makePointCloud(const YAML::Node& cfg);
std::unique_ptr<Display> makeGridMap(const YAML::Node& cfg);
std::unique_ptr<Display> makeMarkers(const YAML::Node& cfg, bool array);
std::unique_ptr<Display> makeRobotModel(const YAML::Node& cfg);
std::unique_ptr<Display> makePlot(const YAML::Node& cfg);
std::unique_ptr<Display> makeMap(const YAML::Node& cfg);
std::unique_ptr<Display> makeSetGoal(const YAML::Node& cfg);
std::unique_ptr<Display> makeImage(const YAML::Node& cfg, bool compressed);
// Image or CompressedImage (topic .../compressed, or compressed: true) with clouds projected on it.
std::unique_ptr<Display> makeAugmentedReality(const YAML::Node& cfg);
// A PointCloud2 field at p, of a PointField datatype, as float.
float readField(const std::uint8_t* p, std::uint8_t datatype);
// The Plots window's shared controls: pause (space), time window.
void plotControls();

// ImGui colour edit of an Rgba (alpha excluded).
bool colorEdit(const char* label, Rgba& color);

} // namespace toolkit_gui

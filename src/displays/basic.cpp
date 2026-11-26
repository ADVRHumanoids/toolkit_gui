// Display base, and the displays without heavy data: Grid, TF, Path, Odometry.
#include "displays/display.hpp"

#include <imgui.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>

namespace lio_viz {

bool Placement::place(const Context& ctx)
{
    if (placed_in == ctx.fixed_frame) {
        return true;
    }
    auto t = ctx.tf->lookup(ctx.fixed_frame, frame, stamp);
    // Older than the TF buffer (or than its newest transform): use the latest at once. Newer: wait
    // a second for its TF.
    if (!t && (ctx.tf->olderThanLatest(ctx.fixed_frame, frame, stamp) ||
               std::chrono::steady_clock::now() - received > std::chrono::seconds(1))) {
        t = ctx.tf->lookup(ctx.fixed_frame, frame, stamp, true);
    }
    if (!t) {
        return false;
    }
    fixed_T_frame = *t;
    placed_in = ctx.fixed_frame;
    return true;
}

bool colorEdit(const char* label, Rgba& color)
{
    float c[3] = { color.r, color.g, color.b };
    if (!ImGui::ColorEdit3(label, c, ImGuiColorEditFlags_NoInputs)) {
        return false;
    }
    color.r = c[0], color.g = c[1], color.b = c[2];
    return true;
}

Display::Display(const YAML::Node& cfg)
  : cfg_(cfg)
  , name_(get<std::string>(cfg, "name", "display"))
  , topic_(get<std::string>(cfg, "topic", ""))
  , enabled_(get<bool>(cfg, "enabled", true))
  , has_topic_(static_cast<bool>(cfg["topic"]))
{
    std::snprintf(topic_buf_, sizeof(topic_buf_), "%s", topic_.c_str());
}

void Display::start(const rclcpp::Node::SharedPtr& node)
{
    node_ = node;
    if (enabled_) {
        subscribe(node_);
    }
}

bool Display::wentBack(const rclcpp::Time& stamp)
{
    if (!jump_.update(stamp.nanoseconds())) {
        return false;
    }
    restart_ = true;
    return true;
}

rclcpp::QoS Display::qos(rclcpp::QoS fallback) const
{
    const auto q = cfg_["qos"];
    if (!q) {
        return fallback;
    }
    rclcpp::QoS out(rclcpp::KeepLast(get<int>(q, "depth", static_cast<int>(fallback.depth()))));
    out.reliability(get<std::string>(q, "reliability", "reliable") == "best_effort"
                      ? rclcpp::ReliabilityPolicy::BestEffort
                      : rclcpp::ReliabilityPolicy::Reliable);
    out.durability(get<std::string>(q, "durability", "volatile") == "transient_local"
                     ? rclcpp::DurabilityPolicy::TransientLocal
                     : rclcpp::DurabilityPolicy::Volatile);
    return out;
}

void Display::panel(const Context& ctx)
{
    (void)ctx;
    ImGui::PushID(name_.c_str());
    bool on = enabled_;
    if (ImGui::Checkbox("##enabled", &on)) {
        enabled_ = on;
        sub_.reset();
        clear();
        if (enabled_ && node_) {
            subscribe(node_);
        }
    }
    ImGui::SameLine();
    const bool open = ImGui::TreeNodeEx(name_.c_str(), ImGuiTreeNodeFlags_SpanAvailWidth);
    if (has_topic_ && enabled_) {
        const auto last = last_ns_.load();
        const double age =
          last ? (std::chrono::steady_clock::now().time_since_epoch().count() - last) * 1e-9 : -1.0;
        ImGui::SameLine();
        if (age < 0.0) {
            ImGui::TextDisabled("no messages");
        } else {
            ImGui::TextDisabled("%llu msgs, %.1f s ago", static_cast<unsigned long long>(count_.load()), age);
        }
    }
    if (open) {
        if (has_topic_ &&
            ImGui::InputText("topic", topic_buf_, sizeof(topic_buf_), ImGuiInputTextFlags_EnterReturnsTrue)) {
            topic_ = topic_buf_;
            sub_.reset();
            clear();
            count_ = 0;
            last_ns_ = 0;
            if (enabled_ && node_) {
                subscribe(node_);
            }
        }
        if (!status_.empty()) {
            ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "%s", status_.c_str());
        }
        settings();
        ImGui::TreePop();
    }
    ImGui::PopID();
}

namespace {

class GridDisplay : public Display
{
  public:
    explicit GridDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , cell_(get<float>(cfg, "cell_size", 1.0f))
      , cells_(get<int>(cfg, "cells", 100))
      , color_(toRgba(cfg["color"], { 160 / 255.0f, 160 / 255.0f, 164 / 255.0f, 1.0f }))
      , alpha_(get<float>(cfg, "alpha", 0.5f))
    {
        has_topic_ = false;
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        (void)ctx;
        if (dirty_) {
            std::vector<ColorVertex> v;
            const float half = cells_ * cell_ / 2.0f;
            for (int k = 0; k <= cells_; ++k) {
                const float a = -half + k * cell_;
                v.push_back(colorVertex(Vec3(a, -half, 0), color_));
                v.push_back(colorVertex(Vec3(a, half, 0), color_));
                v.push_back(colorVertex(Vec3(-half, a, 0), color_));
                v.push_back(colorVertex(Vec3(half, a, 0), color_));
            }
            buffer_.upload(v);
            dirty_ = false;
        }
        scene.colored(buffer_, GL_LINES, Mat4::Identity(), 1.0f, alpha_);
    }

  protected:
    void settings() override
    {
        dirty_ |= ImGui::DragFloat("cell size", &cell_, 0.1f, 0.1f, 100.0f);
        dirty_ |= ImGui::DragInt("cells", &cells_, 1.0f, 1, 1000);
        dirty_ |= colorEdit("color", color_);
        ImGui::SliderFloat("alpha", &alpha_, 0.0f, 1.0f);
    }

  private:
    float cell_;
    int cells_;
    Rgba color_;
    float alpha_;
    bool dirty_ = true;
    GpuBuffer<ColorVertex> buffer_;
};

class TfDisplay : public Display
{
  public:
    explicit TfDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , scale_(get<float>(cfg, "scale", 1.0f))
      , names_(get<bool>(cfg, "show_names", true))
      , axes_(get<bool>(cfg, "show_axes", true))
    {
        has_topic_ = false;
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        for (const auto& f : ctx.tf->frames()) {
            const auto t = ctx.tf->lookup(ctx.fixed_frame, f, rclcpp::Time(), true);
            if (!t) {
                continue;
            }
            if (axes_) {
                scene.axes(*t, 0.1f * scale_, 0.01f * scale_);
            }
            if (names_) {
                scene.label(t->translation() + Vec3(0, 0, 0.05f * scale_), f, { 1, 1, 1, 1 });
            }
        }
    }

  protected:
    void settings() override
    {
        ImGui::DragFloat("scale", &scale_, 0.05f, 0.01f, 100.0f);
        ImGui::Checkbox("names", &names_);
        ImGui::SameLine();
        ImGui::Checkbox("axes", &axes_);
    }

  private:
    float scale_;
    bool names_, axes_;
};

class PathDisplay : public Display
{
  public:
    explicit PathDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , color_(toRgba(cfg["color"], { 25 / 255.0f, 1.0f, 0.0f, 1.0f }))
      , alpha_(get<float>(cfg, "alpha", 1.0f))
      , width_(get<float>(cfg, "line_width_px", 2.0f))
    {
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        nav_msgs::msg::Path::SharedPtr msg;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            msg.swap(pending_);
        }
        if (msg) {
            std::vector<ColorVertex> v;
            v.reserve(msg->poses.size());
            for (const auto& p : msg->poses) {
                const auto& q = p.pose.position;
                v.push_back(colorVertex(Vec3(q.x, q.y, q.z), color_));
            }
            next_ = std::make_unique<GpuBuffer<ColorVertex>>();
            next_->upload(v);
            next_placement_ = Placement{ msg->header.frame_id, msg->header.stamp };
            dirty_color_ = false;
            last_ = msg;
        }
        // The shown path stays until the next one is placed: no blinking while its TF comes.
        if (next_ && next_placement_.place(ctx)) {
            buffer_ = std::move(next_);
            placement_ = next_placement_;
        }
        if (dirty_color_ && last_) {
            std::lock_guard<std::mutex> lock(mutex_);
            pending_ = last_;
            dirty_color_ = false;
        }
        if (!buffer_ || buffer_->empty()) {
            return;
        }
        if (!placement_.place(ctx)) {
            status_ = "no TF " + ctx.fixed_frame + " <- " + placement_.frame;
            return;
        }
        status_ = next_ ? "waiting for TF " + ctx.fixed_frame + " <- " + next_placement_.frame : "";
        scene.colored(*buffer_, GL_LINE_STRIP, placement_.fixed_T_frame.matrix(), width_, alpha_);
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        sub_ = node->create_subscription<nav_msgs::msg::Path>(
          topic_, qos(rclcpp::QoS(5)), [this](nav_msgs::msg::Path::SharedPtr msg) {
              received();
              std::lock_guard<std::mutex> lock(mutex_);
              pending_ = std::move(msg);
          });
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.reset();
        last_.reset();
        buffer_.reset();
        next_.reset();
    }

    void settings() override
    {
        dirty_color_ |= colorEdit("color", color_);
        ImGui::SliderFloat("alpha", &alpha_, 0.0f, 1.0f);
        ImGui::SliderFloat("width (px)", &width_, 1.0f, 10.0f);
    }

  private:
    Rgba color_;
    float alpha_, width_;
    bool dirty_color_ = false;
    nav_msgs::msg::Path::SharedPtr pending_, last_;
    Placement placement_, next_placement_;
    std::unique_ptr<GpuBuffer<ColorVertex>> buffer_, next_;
};

class OdometryDisplay : public Display
{
  public:
    explicit OdometryDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , keep_(get<int>(cfg, "keep", 100))
      , arrow_(get<std::string>(cfg, "shape", "arrow") == "arrow")
      , color_(toRgba(cfg["color"], { 1.0f, 25 / 255.0f, 0.0f, 1.0f }))
      , alpha_(get<float>(cfg, "alpha", 1.0f))
      , shaft_length_(get<float>(cfg, "shaft_length", 1.0f))
      , shaft_radius_(get<float>(cfg, "shaft_radius", 0.05f))
      , head_length_(get<float>(cfg, "head_length", 0.3f))
      , head_radius_(get<float>(cfg, "head_radius", 0.1f))
      , axes_length_(get<float>(cfg, "axes_length", 1.0f))
      , axes_radius_(get<float>(cfg, "axes_radius", 0.1f))
      , position_tolerance_(get<float>(cfg, "position_tolerance", 0.1f))
      , angle_tolerance_(get<float>(cfg, "angle_tolerance", 0.1f))
    {
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& p : inbox_) {
                waiting_.push_back(std::move(p));
            }
            inbox_.clear();
        }
        if (ctx.fixed_frame != fixed_frame_) {
            poses_.clear();
            fixed_frame_ = ctx.fixed_frame;
        }
        while (!waiting_.empty() && waiting_.front().placement.place(ctx)) {
            const auto& w = waiting_.front();
            add(w.placement.fixed_T_frame * w.pose);
            waiting_.pop_front();
        }
        status_ = waiting_.empty() ? "" : "no TF " + ctx.fixed_frame + " <- " + waiting_.front().placement.frame;
        Rgba c = color_;
        c.a = alpha_;
        for (const auto& pose : poses_) {
            if (arrow_) {
                scene.arrow(pose, shaft_length_, shaft_radius_, head_length_, head_radius_, c);
            } else {
                scene.axes(pose, axes_length_, axes_radius_, alpha_);
            }
        }
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
          topic_, qos(rclcpp::QoS(5)), [this](nav_msgs::msg::Odometry::SharedPtr msg) {
              received();
              const auto& p = msg->pose.pose;
              Iso pose = Iso::Identity();
              pose.translate(Vec3(p.position.x, p.position.y, p.position.z));
              pose.rotate(Eigen::Quaternionf(p.orientation.w, p.orientation.x, p.orientation.y,
                                             p.orientation.z)
                            .normalized());
              const bool back = wentBack(msg->header.stamp);
              std::lock_guard<std::mutex> lock(mutex_);
              if (back) {
                  inbox_.clear();
              }
              inbox_.push_back({ Placement{ msg->header.frame_id, msg->header.stamp }, pose });
              if (inbox_.size() > 1000) {
                  inbox_.pop_front();
              }
          });
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        inbox_.clear();
        waiting_.clear();
        poses_.clear();
    }

    void restart() override
    {
        waiting_.clear();
        poses_.clear();
    }

    void settings() override
    {
        ImGui::DragInt("keep", &keep_, 1.0f, 1, 10000);
        int shape = arrow_ ? 0 : 1;
        if (ImGui::Combo("shape", &shape, "Arrow\0Axes\0")) {
            arrow_ = shape == 0;
        }
        colorEdit("color", color_);
        ImGui::SliderFloat("alpha", &alpha_, 0.0f, 1.0f);
        if (arrow_) {
            ImGui::DragFloat("shaft length", &shaft_length_, 0.01f, 0.0f, 10.0f);
            ImGui::DragFloat("shaft radius", &shaft_radius_, 0.005f, 0.0f, 1.0f);
            ImGui::DragFloat("head length", &head_length_, 0.01f, 0.0f, 10.0f);
            ImGui::DragFloat("head radius", &head_radius_, 0.005f, 0.0f, 1.0f);
        } else {
            ImGui::DragFloat("axes length", &axes_length_, 0.01f, 0.0f, 10.0f);
            ImGui::DragFloat("axes radius", &axes_radius_, 0.005f, 0.0f, 1.0f);
        }
        ImGui::DragFloat("position tolerance", &position_tolerance_, 0.01f, 0.0f, 10.0f);
        ImGui::DragFloat("angle tolerance", &angle_tolerance_, 0.01f, 0.0f, 3.14f);
    }

  private:
    // RViz: a pose is kept if it moved past a tolerance from the last kept one. With keep 1 the
    // pose always follows the latest message.
    void add(const Iso& pose)
    {
        if (keep_ > 1 && !poses_.empty()) {
            const Iso& last = poses_.back();
            const float moved = (pose.translation() - last.translation()).norm();
            const float turned = Eigen::AngleAxisf(last.rotation().transpose() * pose.rotation()).angle();
            if (moved < position_tolerance_ && turned < angle_tolerance_) {
                return;
            }
        }
        poses_.push_back(pose);
        while (static_cast<int>(poses_.size()) > keep_) {
            poses_.pop_front();
        }
    }

    struct Pending
    {
        Placement placement;
        Iso pose;
    };
    int keep_;
    bool arrow_;
    Rgba color_;
    float alpha_, shaft_length_, shaft_radius_, head_length_, head_radius_, axes_length_, axes_radius_;
    float position_tolerance_, angle_tolerance_;
    std::deque<Pending> inbox_, waiting_;
    std::deque<Iso> poses_;
    std::string fixed_frame_;
};

} // namespace

std::unique_ptr<Display> makeDisplay(const YAML::Node& cfg)
{
    const auto type = get<std::string>(cfg, "type", "");
    if (type == "Grid") {
        return std::make_unique<GridDisplay>(cfg);
    }
    if (type == "TF") {
        return std::make_unique<TfDisplay>(cfg);
    }
    if (type == "Path") {
        return std::make_unique<PathDisplay>(cfg);
    }
    if (type == "Odometry") {
        return std::make_unique<OdometryDisplay>(cfg);
    }
    if (type == "PointCloud2") {
        return makePointCloud(cfg);
    }
    if (type == "GridMap") {
        return makeGridMap(cfg);
    }
    if (type == "Marker" || type == "MarkerArray") {
        return makeMarkers(cfg, type == "MarkerArray");
    }
    if (type == "RobotModel") {
        return makeRobotModel(cfg);
    }
    throw std::invalid_argument("Display '" + get<std::string>(cfg, "name", "") +
                                "': unknown type '" + type + "'");
}

} // namespace lio_viz

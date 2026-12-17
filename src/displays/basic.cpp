// Display base, and the displays without heavy data: Grid, TF, Path, Odometry.
#include "add_display.hpp"
#include "displays/covariance.hpp"
#include "displays/display.hpp"

#include <imgui.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>

namespace toolkit_gui {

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

bool Display::topicField(const char* label, char* buf, std::size_t size, const std::vector<std::string>& msg_types)
{
    ImGui::PushID(label);
    const ImGuiStyle& style = ImGui::GetStyle();
    ImGui::SetNextItemWidth(ImGui::CalcItemWidth() - ImGui::GetFrameHeight() - style.ItemInnerSpacing.x);
    bool done = ImGui::InputText("##input", buf, size, ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine(0.0f, style.ItemInnerSpacing.x);
    if (node_) {
        done |= topicCombo("##topics", *node_, msg_types, buf, size);
    }
    ImGui::SameLine(0.0f, style.ItemInnerSpacing.x);
    ImGui::TextUnformatted(label);
    ImGui::PopID();
    return done;
}

bool Display::panel(const Context& ctx)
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
    bool remove = false;
    if (ImGui::BeginPopupContextItem("menu")) {
        remove = ImGui::MenuItem("remove");
        ImGui::EndPopup();
    }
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
        if (has_topic_ && topicField("topic", topic_buf_, sizeof(topic_buf_), msgTypesOf(get<std::string>(cfg_, "type", "")))) {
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
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.55f, 0.15f, 0.15f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.7f, 0.2f, 0.2f, 1.0f));
        remove |= ImGui::Button("x remove");
        ImGui::PopStyleColor(2);
        ImGui::TreePop();
    }
    ImGui::PopID();
    return remove;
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

// RViz's Odometry, plus what debugging an estimator needs: the position covariance as an
// ellipsoid and the yaw's as a fan (k σ), a trail of every pose, and the body velocity as an arrow
// with its covariance at the tip. A twist-only message (pose covariance[0] < 0, ROS's "unknown")
// is drawn at its child frame's TF pose.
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
        const YAML::Node cov = cfg["covariance"], trail = cfg["trail"], twist = cfg["twist"];
        cov_.enabled = cov && get<bool>(cov, "enabled", true);
        cov_.sigmas = cov ? get<float>(cov, "sigmas", 3.0f) : 3.0f;
        cov_.color = toRgba(cov ? cov["color"] : YAML::Node(), { 1.0f, 0.8f, 0.2f, 1.0f });
        cov_.alpha = cov ? get<float>(cov, "alpha", 0.3f) : 0.3f;
        cov_.orientation = cov && get<bool>(cov, "orientation", true);
        trail_.enabled = trail && get<bool>(trail, "enabled", true);
        trail_.keep = trail ? get<int>(trail, "keep", 20000) : 20000;
        trail_.color = toRgba(trail ? trail["color"] : YAML::Node(), color_);
        trail_.width = trail ? get<float>(trail, "line_width_px", 2.0f) : 2.0f;
        twist_.enabled = twist && get<bool>(twist, "enabled", true);
        twist_.scale = twist ? get<float>(twist, "scale", 1.0f) : 1.0f;
        twist_.color = toRgba(twist ? twist["color"] : YAML::Node(), { 0.2f, 0.6f, 1.0f, 1.0f });
        twist_.sigmas = twist ? get<float>(twist, "sigmas", 3.0f) : 3.0f;
        twist_.radius = twist ? get<float>(twist, "shaft_radius", 0.02f) : 0.02f;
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
            restart();
            fixed_frame_ = ctx.fixed_frame;
        }
        bool trail_changed = false;
        while (!waiting_.empty() && waiting_.front().placement.place(ctx)) {
            const Kept k = toFixed(waiting_.front());
            waiting_.pop_front();
            add(k);
            trail_points_.push_back(colorVertex(k.pose.translation(), trail_.color));
            while (static_cast<int>(trail_points_.size()) > trail_.keep) {
                trail_points_.pop_front();
            }
            trail_changed = true;
        }
        status_ = waiting_.empty() ? "" : "no TF " + ctx.fixed_frame + " <- " + waiting_.front().placement.frame;

        Rgba c = color_;
        c.a = alpha_;
        for (const auto& k : kept_) {
            if (arrow_) {
                scene.arrow(k.pose, shaft_length_, shaft_radius_, head_length_, head_radius_, c);
            } else {
                scene.axes(k.pose, axes_length_, axes_radius_, alpha_);
            }
        }
        if (trail_.enabled && trail_changed) {
            trail_buffer_.upload(std::vector<ColorVertex>(trail_points_.begin(), trail_points_.end()));
        }
        if (trail_.enabled && !trail_buffer_.empty()) {
            scene.colored(trail_buffer_, GL_LINE_STRIP, Mat4::Identity(), trail_.width, alpha_);
        }
        std::vector<ColorVertex> fan;
        for (const auto& k : kept_) {
            drawUncertainty(scene, k, fan);
        }
        if (!fan.empty()) {
            fan_buffer_.upload(fan);
            scene.colored(fan_buffer_, GL_LINES, Mat4::Identity(), 2.0f, 1.0f);
        }
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
          topic_, qos(rclcpp::QoS(5)), [this](nav_msgs::msg::Odometry::SharedPtr msg) {
              received();
              Pending p;
              const auto& pose = msg->pose.pose;
              const auto& pc = msg->pose.covariance;
              p.twist_only = pc[0] < 0.0;
              if (p.twist_only) {
                  p.placement = Placement{ msg->child_frame_id, msg->header.stamp };
              } else {
                  p.placement = Placement{ msg->header.frame_id, msg->header.stamp };
                  p.pose.translate(Vec3(pose.position.x, pose.position.y, pose.position.z));
                  p.pose.rotate(
                    Eigen::Quaternionf(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
                      .normalized());
                  for (int i = 0; i < 3; ++i) {
                      for (int j = 0; j < 3; ++j) {
                          p.position_cov(i, j) = pc[6 * i + j];
                      }
                  }
                  p.yaw_variance = pc[35];
              }
              const auto& v = msg->twist.twist.linear;
              p.velocity = Vec3(v.x, v.y, v.z);
              for (int i = 0; i < 3; ++i) {
                  for (int j = 0; j < 3; ++j) {
                      p.velocity_cov(i, j) = msg->twist.covariance[6 * i + j];
                  }
              }
              const bool back = wentBack(msg->header.stamp);
              std::lock_guard<std::mutex> lock(mutex_);
              if (back) {
                  inbox_.clear();
              }
              inbox_.push_back(std::move(p));
              if (inbox_.size() > 1000) {
                  inbox_.pop_front();
              }
          });
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        inbox_.clear();
        restart();
    }

    void restart() override
    {
        waiting_.clear();
        kept_.clear();
        trail_points_.clear();
        trail_buffer_.upload({});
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
        ImGui::Checkbox("covariance", &cov_.enabled);
        if (cov_.enabled) {
            ImGui::SameLine();
            ImGui::Checkbox("yaw fan", &cov_.orientation);
            ImGui::SliderFloat("sigmas", &cov_.sigmas, 0.5f, 10.0f);
            colorEdit("covariance color", cov_.color);
            ImGui::SliderFloat("covariance alpha", &cov_.alpha, 0.0f, 1.0f);
        }
        ImGui::Checkbox("trail", &trail_.enabled);
        if (trail_.enabled) {
            ImGui::SameLine();
            ImGui::TextDisabled("%zu poses", trail_points_.size());
            ImGui::SliderFloat("trail width (px)", &trail_.width, 1.0f, 10.0f);
        }
        ImGui::Checkbox("velocity", &twist_.enabled);
        if (twist_.enabled) {
            ImGui::DragFloat("velocity scale (s)", &twist_.scale, 0.01f, 0.01f, 100.0f);
            ImGui::SliderFloat("velocity sigmas", &twist_.sigmas, 0.0f, 10.0f);
            colorEdit("velocity color", twist_.color);
        }
    }

  private:
    struct Pending
    {
        Placement placement;
        Iso pose = Iso::Identity(); // in placement.frame
        bool twist_only = false;
        Eigen::Matrix3d position_cov = Eigen::Matrix3d::Constant(-1.0); // header frame
        double yaw_variance = -1.0;
        Vec3 velocity = Vec3::Zero(); // child frame
        Eigen::Matrix3d velocity_cov = Eigen::Matrix3d::Zero(); // child frame
    };
    // In the fixed frame.
    struct Kept
    {
        Iso pose = Iso::Identity();
        std::optional<Ellipsoid> position;
        float yaw_sigma = -1.0f;
        Vec3 velocity = Vec3::Zero();
        std::optional<Ellipsoid> velocity_cov;
    };

    Kept toFixed(const Pending& p) const
    {
        Kept k;
        k.pose = p.placement.fixed_T_frame * p.pose;
        const Eigen::Matrix3d R_frame = p.placement.fixed_T_frame.linear().cast<double>();
        if (!p.twist_only && p.position_cov(0, 0) > 0.0) {
            k.position = ellipsoid(R_frame * p.position_cov * R_frame.transpose(), 1.0);
        }
        if (!p.twist_only && p.yaw_variance > 0.0) {
            k.yaw_sigma = static_cast<float>(std::sqrt(p.yaw_variance));
        }
        const Eigen::Matrix3d R_child = k.pose.linear().cast<double>();
        k.velocity = k.pose.linear() * p.velocity;
        if (p.velocity_cov(0, 0) > 0.0) {
            k.velocity_cov = ellipsoid(R_child * p.velocity_cov * R_child.transpose(), 1.0);
        }
        return k;
    }

    void drawUncertainty(Scene& scene, const Kept& k, std::vector<ColorVertex>& fan) const
    {
        const Vec3 p = k.pose.translation();
        if (cov_.enabled && k.position) {
            Rgba c = cov_.color;
            c.a = cov_.alpha;
            Iso e = Iso::Identity();
            e.translate(p);
            e.linear() = k.position->axes;
            scene.ellipsoid(e, k.position->diameter * cov_.sigmas, c);
        }
        if (cov_.enabled && cov_.orientation && k.yaw_sigma > 0.0f) {
            // ±k σ about the vertical from the heading, at the arrow's length.
            const Vec3 x = k.pose.linear().col(0);
            const float heading = std::atan2(x.y(), x.x());
            const float half = std::min(cov_.sigmas * k.yaw_sigma, 3.14159f);
            const float r = arrow_ ? shaft_length_ + head_length_ : axes_length_;
            const int n = 16;
            Vec3 prev = p;
            for (int i = 0; i <= n; ++i) {
                const float a = heading - half + 2.0f * half * i / n;
                const Vec3 q = p + r * Vec3(std::cos(a), std::sin(a), 0.0f);
                fan.push_back(colorVertex(prev, cov_.color));
                fan.push_back(colorVertex(q, cov_.color));
                prev = q;
            }
            fan.push_back(colorVertex(prev, cov_.color));
            fan.push_back(colorVertex(p, cov_.color));
        }
        const float speed = k.velocity.norm();
        if (twist_.enabled && speed > 1e-4f) {
            // Arrow along x: a frame with x along the velocity.
            const Vec3 x = k.velocity / speed;
            const Vec3 ref = std::abs(x.z()) < 0.9f ? Vec3::UnitZ() : Vec3::UnitY();
            const Vec3 y = ref.cross(x).normalized();
            Iso a = Iso::Identity();
            a.translate(p);
            a.linear() << x, y, x.cross(y);
            const float length = speed * twist_.scale;
            const float head = std::min(0.3f * length, 0.15f);
            scene.arrow(a, length - head, twist_.radius, head, 2.5f * twist_.radius, twist_.color);
            if (k.velocity_cov && twist_.sigmas > 0.0f) {
                Rgba c = twist_.color;
                c.a = 0.3f;
                Iso e = Iso::Identity();
                e.translate(p + k.velocity * twist_.scale);
                e.linear() = k.velocity_cov->axes;
                scene.ellipsoid(e, k.velocity_cov->diameter * twist_.sigmas * twist_.scale, c);
            }
        }
    }

    // RViz: a pose is kept if it moved past a tolerance from the last kept one. With keep 1 the
    // pose always follows the latest message.
    void add(const Kept& k)
    {
        if (keep_ > 1 && !kept_.empty()) {
            const Iso& last = kept_.back().pose;
            const float moved = (k.pose.translation() - last.translation()).norm();
            const float turned = Eigen::AngleAxisf(last.rotation().transpose() * k.pose.rotation()).angle();
            if (moved < position_tolerance_ && turned < angle_tolerance_) {
                return;
            }
        }
        kept_.push_back(k);
        while (static_cast<int>(kept_.size()) > keep_) {
            kept_.pop_front();
        }
    }

    int keep_;
    bool arrow_;
    Rgba color_;
    float alpha_, shaft_length_, shaft_radius_, head_length_, head_radius_, axes_length_, axes_radius_;
    float position_tolerance_, angle_tolerance_;
    struct
    {
        bool enabled = false, orientation = true;
        float sigmas = 3.0f, alpha = 0.3f;
        Rgba color;
    } cov_;
    struct
    {
        bool enabled = false;
        int keep = 20000;
        float width = 2.0f;
        Rgba color;
    } trail_;
    struct
    {
        bool enabled = false;
        float scale = 1.0f, sigmas = 3.0f, radius = 0.02f;
        Rgba color;
    } twist_;
    std::deque<Pending> inbox_, waiting_;
    std::deque<Kept> kept_;
    std::deque<ColorVertex> trail_points_;
    GpuBuffer<ColorVertex> trail_buffer_, fan_buffer_;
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
    if (type == "Plot") {
        return makePlot(cfg);
    }
    if (type == "Map") {
        return makeMap(cfg);
    }
    if (type == "SetGoal") {
        return makeSetGoal(cfg);
    }
    if (type == "Image" || type == "CompressedImage") {
        return makeImage(cfg, type == "CompressedImage");
    }
    if (type == "AugmentedReality") {
        return makeAugmentedReality(cfg);
    }
    throw std::invalid_argument("Display '" + get<std::string>(cfg, "name", "") +
                                "': unknown type '" + type + "'");
}

} // namespace toolkit_gui

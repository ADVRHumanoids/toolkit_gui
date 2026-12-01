// RViz's 2D Goal Pose tool: G (or the button) arms it, then press on the ground (z = 0 of the
// fixed frame) for the position and drag for the heading; the release publishes a PoseStamped in
// the fixed frame. Esc disarms.
#include "displays/display.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <imgui.h>

#include <cmath>

namespace toolkit_gui {

namespace {

class SetGoalDisplay : public Display
{
  public:
    explicit SetGoalDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , color_(toRgba(cfg["color"], { 0.0f, 1.0f, 0.0f, 1.0f }))
      , length_(get<float>(cfg, "arrow_length", 1.0f))
    {
    }

    bool capturesMouse() const override { return armed_; }

    void draw(Scene& scene, const Context& ctx) override
    {
        const ImGuiIO& io = ImGui::GetIO();
        if (!io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_G)) {
            armed_ = true;
        }
        if (armed_ && !io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_Escape)) {
            armed_ = dragging_ = false;
        }
        const Eigen::Vector2f mouse(io.MousePos.x, io.MousePos.y);
        if (armed_ && !dragging_ && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.WantCaptureMouse) {
            if (const auto p = scene.unprojectToPlane(mouse, 0.0f)) {
                start_ = *p;
                yaw_ = 0.0f;
                dragging_ = true;
            }
        }
        if (dragging_) {
            if (const auto p = scene.unprojectToPlane(mouse, 0.0f); p && (*p - start_).head<2>().norm() > 1e-3f) {
                yaw_ = std::atan2(p->y() - start_.y(), p->x() - start_.x());
            }
            if (ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
                publish(ctx);
                dragging_ = armed_ = false;
            } else {
                arrow(scene, Iso(Eigen::Translation3f(start_) * Eigen::AngleAxisf(yaw_, Vec3::UnitZ())), 1.0f);
            }
        }
        if (goal_ && goal_placement_.place(ctx)) {
            arrow(scene, goal_placement_.fixed_T_frame * *goal_, 0.5f);
        }
        status_ = armed_ ? "press on the ground for the position, drag for the heading (Esc cancels)" : "";
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(topic_, rclcpp::QoS(10));
    }

    void clear() override
    {
        pub_.reset();
        armed_ = dragging_ = false;
    }

    void settings() override
    {
        if (ImGui::Button(armed_ ? "click in the view..." : "set goal (G)")) {
            armed_ = !armed_;
        }
        colorEdit("color", color_);
        ImGui::SliderFloat("arrow length (m)", &length_, 0.1f, 5.0f);
        if (goal_) {
            ImGui::TextDisabled("last: %.2f, %.2f, yaw %.2f in %s", goal_->translation().x(),
                                goal_->translation().y(), last_yaw_, goal_placement_.frame.c_str());
        }
    }

  private:
    void arrow(Scene& scene, const Iso& pose, float alpha)
    {
        Rgba c = color_;
        c.a = alpha;
        scene.arrow(pose, length_ * 0.77f, length_ * 0.05f, length_ * 0.23f, length_ * 0.1f, c);
    }

    void publish(const Context& ctx)
    {
        if (!pub_) {
            return;
        }
        geometry_msgs::msg::PoseStamped msg;
        msg.header.frame_id = ctx.fixed_frame;
        msg.header.stamp = ctx.node->now();
        msg.pose.position.x = start_.x();
        msg.pose.position.y = start_.y();
        msg.pose.orientation.z = std::sin(yaw_ / 2.0f);
        msg.pose.orientation.w = std::cos(yaw_ / 2.0f);
        pub_->publish(msg);
        received();
        RCLCPP_INFO(ctx.node->get_logger(), "%s: goal %.2f, %.2f, yaw %.2f in %s on %s", name_.c_str(), start_.x(),
                    start_.y(), yaw_, ctx.fixed_frame.c_str(), topic_.c_str());
        // Drawn where it was set, also after the fixed frame changes.
        goal_ = Iso(Eigen::Translation3f(start_) * Eigen::AngleAxisf(yaw_, Vec3::UnitZ()));
        goal_placement_ = Placement{ ctx.fixed_frame, rclcpp::Time(0, 0, ctx.node->get_clock()->get_clock_type()) };
        last_yaw_ = yaw_;
    }

    Rgba color_;
    float length_;
    bool armed_ = false, dragging_ = false;
    Vec3 start_ = Vec3::Zero();
    float yaw_ = 0.0f, last_yaw_ = 0.0f;
    std::optional<Iso> goal_;
    Placement goal_placement_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
};

} // namespace

std::unique_ptr<Display> makeSetGoal(const YAML::Node& cfg)
{
    return std::make_unique<SetGoalDisplay>(cfg);
}

} // namespace toolkit_gui

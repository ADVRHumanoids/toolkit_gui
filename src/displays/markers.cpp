// RViz Marker and MarkerArray, for the types lio_mapping publishes: LINE_LIST, LINE_STRIP, POINTS,
// SPHERE_LIST, CUBE_LIST, TEXT_VIEW_FACING and single SPHERE, CUBE, CYLINDER, ARROW.
#include "displays/display.hpp"

#include <imgui.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <cmath>
#include <map>
#include <utility>

namespace toolkit_gui {

namespace {

using visualization_msgs::msg::Marker;

constexpr float kPi = 3.14159265358979f;

Rgba toRgba(const std_msgs::msg::ColorRGBA& c)
{
    return { c.r, c.g, c.b, c.a };
}

Iso toIso(const geometry_msgs::msg::Pose& p)
{
    Iso out = Iso::Identity();
    out.translate(Vec3(p.position.x, p.position.y, p.position.z));
    Eigen::Quaternionf q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    out.rotate(q.norm() > 1e-6f ? q.normalized() : Eigen::Quaternionf::Identity());
    return out;
}

// Spheres or boxes at the marker's points as one mesh, in the marker frame.
std::vector<MeshVertex> bakeList(const Marker& m, std::vector<std::uint32_t>& indices)
{
    const Vec3 half(m.scale.x / 2.0, m.scale.y / 2.0, m.scale.z / 2.0);
    const bool sphere = m.type == Marker::SPHERE_LIST;
    std::vector<MeshVertex> out;
    for (std::size_t k = 0; k < m.points.size(); ++k) {
        const Vec3 c(m.points[k].x, m.points[k].y, m.points[k].z);
        const ColorVertex col = colorVertex(Vec3::Zero(), toRgba(k < m.colors.size() ? m.colors[k] : m.color));
        const auto base = static_cast<std::uint32_t>(out.size());
        auto push = [&](const Vec3& unit, const Vec3& n) {
            const Vec3 p = c + unit.cwiseProduct(half);
            out.push_back({ p.x(), p.y(), p.z(), n.x(), n.y(), n.z(), col.r, col.g, col.b, col.a });
        };
        if (sphere) {
            constexpr int kRings = 6, kSegments = 10;
            for (int r = 0; r <= kRings; ++r) {
                const float polar = kPi * r / kRings;
                for (int s = 0; s <= kSegments; ++s) {
                    const float a = 2.0f * kPi * s / kSegments;
                    const Vec3 u(std::sin(polar) * std::cos(a), std::sin(polar) * std::sin(a), std::cos(polar));
                    push(u, u);
                }
            }
            for (int r = 0; r < kRings; ++r) {
                for (int s = 0; s < kSegments; ++s) {
                    const std::uint32_t a = base + r * (kSegments + 1) + s, b = a + kSegments + 1;
                    indices.insert(indices.end(), { a, b, a + 1, a + 1, b, b + 1 });
                }
            }
        } else {
            for (int axis = 0; axis < 3; ++axis) {
                for (float sign : { -1.0f, 1.0f }) {
                    Vec3 n = Vec3::Zero();
                    n[axis] = sign;
                    const Vec3 u = Vec3::Unit((axis + 1) % 3), w = Vec3::Unit((axis + 2) % 3);
                    const auto f = static_cast<std::uint32_t>(out.size());
                    push(n - u - w, n);
                    push(n + u - w, n);
                    push(n + u + w, n);
                    push(n - u + w, n);
                    indices.insert(indices.end(), { f, f + 1, f + 2, f, f + 2, f + 3 });
                }
            }
        }
    }
    return out;
}

class MarkerDisplay : public Display
{
  public:
    MarkerDisplay(const YAML::Node& cfg, bool array)
      : Display(cfg)
      , array_(array)
      , line_px_(get<float>(cfg, "line_px", 2.0f))
      , on_top_(get<bool>(cfg, "on_top", false))
      , outline_(get<bool>(cfg, "outline", false))
    {
        if (const auto pick = cfg["pick"]) {
            pick_node_ = get<std::string>(pick, "node", "");
            pick_param_ = get<std::string>(pick, "param", "");
            pick_ns_ = get<std::string>(pick, "ns", "");
        }
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        std::vector<Marker> inbox;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            inbox.swap(inbox_);
        }
        for (auto& m : inbox) {
            apply(std::move(m));
        }
        std::size_t unplaced = 0;
        for (auto& [key, item] : items_) {
            if (!item.placement.place(ctx)) {
                ++unplaced;
                continue;
            }
            drawItem(scene, item);
            if (pick_client_ && item.marker.ns == pick_ns_ && item.marker.type == Marker::SPHERE_LIST) {
                pick(scene, ctx, item);
            }
        }
        status_ = std::to_string(items_.size()) + " markers" +
                  (unplaced ? ", " + std::to_string(unplaced) + " waiting for TF" : "");
        if (pick_client_) {
            status_ += "\nleft click a sphere: " + pick_node_ + " " + pick_param_ + " = its index" +
                       (picked_ >= 0 ? " (now " + std::to_string(picked_) + ", click again: -1)" : "");
        }
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        if (!pick_node_.empty() && !pick_param_.empty() && !pick_client_) {
            pick_client_ = std::make_shared<rclcpp::AsyncParametersClient>(node, pick_node_);
        }
        if (array_) {
            sub_ = node->create_subscription<visualization_msgs::msg::MarkerArray>(
              topic_, qos(rclcpp::QoS(5)), [this](visualization_msgs::msg::MarkerArray::SharedPtr msg) {
                  received();
                  bool back = false;
                  for (const auto& m : msg->markers) {
                      back |= wentBack(m.header.stamp);
                  }
                  std::lock_guard<std::mutex> lock(mutex_);
                  if (back) {
                      inbox_.clear();
                  }
                  for (auto& m : msg->markers) {
                      inbox_.push_back(std::move(m));
                  }
              });
        } else {
            sub_ = node->create_subscription<Marker>(topic_, qos(rclcpp::QoS(5)),
                                                     [this](Marker::SharedPtr msg) {
                                                         received();
                                                         const bool back = wentBack(msg->header.stamp);
                                                         std::lock_guard<std::mutex> lock(mutex_);
                                                         if (back) {
                                                             inbox_.clear();
                                                         }
                                                         inbox_.push_back(std::move(*msg));
                                                     });
        }
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        inbox_.clear();
        items_.clear();
    }

    void restart() override
    {
        items_.clear();
        picked_ = -1;
    }

    void settings() override
    {
        ImGui::SliderFloat("line width (px per 0.1 m)", &line_px_, 0.5f, 10.0f);
        ImGui::Checkbox("lines on top", &on_top_);
        ImGui::SameLine();
        ImGui::Checkbox("outline", &outline_);
    }

  private:
    struct Item
    {
        Marker marker;
        Placement placement;
        Iso pose = Iso::Identity();
        std::unique_ptr<GpuBuffer<ColorVertex>> lines;
        std::unique_ptr<GpuBuffer<ColorVertex>> outline; // lines in black, drawn wider behind them
        std::unique_ptr<GpuBuffer<MeshVertex>> mesh;
    };

    void apply(Marker m)
    {
        if (m.action == Marker::DELETEALL) {
            items_.clear();
            return;
        }
        const auto key = std::make_pair(m.ns, m.id);
        if (m.action == Marker::DELETE) {
            items_.erase(key);
            return;
        }
        Item item;
        item.placement = Placement{ m.header.frame_id, m.header.stamp };
        item.pose = toIso(m.pose);
        if (m.type == Marker::LINE_LIST || m.type == Marker::LINE_STRIP || m.type == Marker::POINTS) {
            std::vector<ColorVertex> v;
            for (std::size_t k = 0; k < m.points.size(); ++k) {
                const auto& p = m.points[k];
                v.push_back(colorVertex(Vec3(p.x, p.y, p.z), toRgba(k < m.colors.size() ? m.colors[k] : m.color)));
            }
            item.lines = std::make_unique<GpuBuffer<ColorVertex>>();
            item.lines->upload(v);
            for (auto& c : v) {
                c.r = c.g = c.b = 0;
                c.a = 220;
            }
            item.outline = std::make_unique<GpuBuffer<ColorVertex>>();
            item.outline->upload(v);
        } else if (m.type == Marker::SPHERE_LIST || m.type == Marker::CUBE_LIST) {
            std::vector<std::uint32_t> indices;
            const auto v = bakeList(m, indices);
            item.mesh = std::make_unique<GpuBuffer<MeshVertex>>();
            item.mesh->upload(indices.empty() ? std::vector<MeshVertex>{} : v, indices);
        }
        item.marker = std::move(m);
        items_[key] = std::move(item);
    }

    void drawItem(Scene& scene, const Item& item)
    {
        const Marker& m = item.marker;
        const Iso pose = item.placement.fixed_T_frame * item.pose;
        const Vec3 scale(m.scale.x, m.scale.y, m.scale.z);
        const Rgba color = toRgba(m.color);
        switch (m.type) {
            case Marker::LINE_LIST:
            case Marker::LINE_STRIP: {
                const GLenum mode = m.type == Marker::LINE_LIST ? GL_LINES : GL_LINE_STRIP;
                const float width = std::max(1.0f, scale.x() * 10.0f * line_px_);
                if (on_top_) {
                    glDisable(GL_DEPTH_TEST);
                }
                if (outline_) {
                    scene.colored(*item.outline, mode, pose.matrix(), width + 3.0f);
                }
                scene.colored(*item.lines, mode, pose.matrix(), width);
                glEnable(GL_DEPTH_TEST);
                break;
            }
            case Marker::POINTS:
                scene.colored(*item.lines, GL_POINTS, pose.matrix(), std::max(2.0f, scale.x() * 40.0f));
                break;
            case Marker::SPHERE_LIST:
            case Marker::CUBE_LIST:
                scene.mesh(*item.mesh, pose.matrix(), { 1, 1, 1, 1 });
                break;
            case Marker::TEXT_VIEW_FACING:
                scene.label(pose.translation(), m.text, color);
                break;
            case Marker::SPHERE:
                scene.sphere(pose.translation(), scale, color);
                break;
            case Marker::CUBE:
                scene.box(pose, scale, color);
                break;
            case Marker::CYLINDER:
                scene.cylinder(pose, scale.x() / 2.0f, scale.z(), color);
                break;
            case Marker::ARROW:
                scene.arrow(pose, scale.x() * 0.77f, scale.y() / 2.0f, scale.x() * 0.23f, scale.z(), color);
                break;
            default: break;
        }
    }

    // Left click on a sphere of the pick namespace: sets the pick node's parameter to the sphere's
    // index (slam_map_viewer: keyframe -> KeyframeCloud), or to -1 on the picked one.
    void pick(Scene& scene, const Context& ctx, const Item& item)
    {
        const Iso pose = item.placement.fixed_T_frame * item.pose;
        const auto& points = item.marker.points;
        if (picked_ >= 0 && static_cast<std::size_t>(picked_) < points.size()) {
            const auto& p = points[picked_];
            scene.sphere(pose * Vec3(p.x, p.y, p.z), Vec3::Constant(item.marker.scale.x * 1.8f),
                         { 1.0f, 0.0f, 1.0f, 0.5f });
        }
        if (!ctx.click) {
            return;
        }
        int best = -1;
        float best_px = 12.0f;
        for (std::size_t k = 0; k < points.size(); ++k) {
            const auto s = scene.project(pose * Vec3(points[k].x, points[k].y, points[k].z));
            if (s && (*s - *ctx.click).norm() < best_px) {
                best_px = (*s - *ctx.click).norm();
                best = static_cast<int>(k);
            }
        }
        if (best < 0) {
            return;
        }
        picked_ = best == picked_ ? -1 : best;
        if (!pick_client_->service_is_ready()) {
            RCLCPP_WARN(ctx.node->get_logger(), "%s: no parameter service on %s", name_.c_str(),
                        pick_node_.c_str());
        }
        pick_client_->set_parameters({ rclcpp::Parameter(pick_param_, static_cast<int64_t>(picked_)) });
    }

    bool array_;
    std::string pick_node_, pick_param_, pick_ns_;
    std::shared_ptr<rclcpp::AsyncParametersClient> pick_client_;
    int picked_ = -1;
    float line_px_;
    bool on_top_, outline_;
    std::vector<Marker> inbox_;
    std::map<std::pair<std::string, int>, Item> items_;
};

} // namespace

std::unique_ptr<Display> makeMarkers(const YAML::Node& cfg, bool array)
{
    return std::make_unique<MarkerDisplay>(cfg, array);
}

} // namespace toolkit_gui

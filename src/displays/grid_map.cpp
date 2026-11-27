// grid_map_rviz_plugin's GridMap: a height layer as a surface, coloured by a layer.
#include "displays/display.hpp"

#include <grid_map_msgs/msg/grid_map.hpp>
#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace toolkit_gui {

namespace {

class GridMapDisplay : public Display
{
  public:
    explicit GridMapDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , height_layer_(get<std::string>(cfg, "height_layer", "elevation"))
      , color_layer_(get<std::string>(cfg, "color_layer", "elevation"))
      , use_layer_color_(get<std::string>(cfg, "color_transformer", "intensity") == "intensity")
      , rainbow_(get<bool>(cfg, "use_rainbow", true))
      , color_(toRgba(cfg["color"], { 200 / 255.0f, 200 / 255.0f, 200 / 255.0f, 1.0f }))
      , alpha_(get<float>(cfg, "alpha", 1.0f))
      , grid_lines_(get<bool>(cfg, "grid_lines", false))
      , autocompute_(get<bool>(cfg, "autocompute", true))
      , min_(get<float>(cfg, "min", -1.0f))
      , max_(get<float>(cfg, "max", 1.0f))
    {
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pending_) {
                msg_ = std::move(pending_);
                dirty_ = true;
            }
        }
        if (dirty_ && msg_) {
            next_surface_ = std::make_unique<GpuBuffer<MeshVertex>>();
            next_lines_ = std::make_unique<GpuBuffer<ColorVertex>>();
            build(*msg_);
            next_placement_ = Placement{ msg_->header.frame_id, msg_->header.stamp };
            dirty_ = false;
        }
        // The shown map stays until the next one is placed: no blinking while its TF comes.
        if (next_surface_ && next_placement_.place(ctx)) {
            surface_ = std::move(next_surface_);
            lines_ = std::move(next_lines_);
            placement_ = next_placement_;
        }
        if (!surface_ || surface_->empty()) {
            return;
        }
        if (!placement_.place(ctx)) {
            status_ = "no TF " + ctx.fixed_frame + " <- " + placement_.frame;
            return;
        }
        const Mat4 model = placement_.fixed_T_frame.matrix();
        scene.mesh(*surface_, model, { 1.0f, 1.0f, 1.0f, alpha_ });
        if (grid_lines_) {
            scene.colored(*lines_, GL_LINES, model, 1.0f, alpha_);
        }
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        sub_ = node->create_subscription<grid_map_msgs::msg::GridMap>(
          topic_, qos(rclcpp::QoS(1)), [this](grid_map_msgs::msg::GridMap::SharedPtr msg) {
              received();
              std::lock_guard<std::mutex> lock(mutex_);
              pending_ = std::move(msg);
          });
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.reset();
        msg_.reset();
        surface_.reset();
        lines_.reset();
        next_surface_.reset();
        next_lines_.reset();
    }

    void settings() override
    {
        if (msg_) {
            dirty_ |= layerCombo("height layer", height_layer_);
            dirty_ |= layerCombo("color layer", color_layer_);
        }
        int mode = use_layer_color_ ? 0 : 1;
        if (ImGui::Combo("color", &mode, "IntensityLayer\0FlatColor\0")) {
            use_layer_color_ = mode == 0;
            dirty_ = true;
        }
        if (use_layer_color_) {
            dirty_ |= ImGui::Checkbox("rainbow", &rainbow_);
            dirty_ |= ImGui::Checkbox("autocompute bounds", &autocompute_);
            if (!autocompute_) {
                dirty_ |= ImGui::DragFloatRange2("bounds", &min_, &max_, 0.01f);
            }
        } else {
            dirty_ |= colorEdit("flat color", color_);
        }
        ImGui::SliderFloat("alpha", &alpha_, 0.0f, 1.0f);
        ImGui::Checkbox("grid lines", &grid_lines_);
    }

  private:
    bool layerCombo(const char* label, std::string& layer)
    {
        bool changed = false;
        if (ImGui::BeginCombo(label, layer.c_str())) {
            for (const auto& l : msg_->layers) {
                if (ImGui::Selectable(l.c_str(), l == layer)) {
                    layer = l;
                    changed = true;
                }
            }
            ImGui::EndCombo();
        }
        return changed;
    }

    // Layer as data[j * rows + i] (grid_map's column-major); empty if absent or malformed.
    static std::vector<float> layer(const grid_map_msgs::msg::GridMap& msg,
                                    const std::string& name,
                                    int rows,
                                    int cols)
    {
        const auto it = std::find(msg.layers.begin(), msg.layers.end(), name);
        if (it == msg.layers.end() || static_cast<std::size_t>(it - msg.layers.begin()) >= msg.data.size()) {
            return {};
        }
        const auto& array = msg.data[it - msg.layers.begin()];
        if (array.data.size() != static_cast<std::size_t>(rows) * cols) {
            return {};
        }
        const auto& dims = array.layout.dim;
        if (dims.size() >= 2 && dims[0].label == "row_index") {
            std::vector<float> out(array.data.size());
            for (int i = 0; i < rows; ++i) {
                for (int j = 0; j < cols; ++j) {
                    out[static_cast<std::size_t>(j) * rows + i] = array.data[static_cast<std::size_t>(i) * cols + j];
                }
            }
            return out;
        }
        return array.data;
    }

    void build(const grid_map_msgs::msg::GridMap& msg)
    {
        const float res = static_cast<float>(msg.info.resolution);
        const int rows = res > 0.0f ? static_cast<int>(std::lround(msg.info.length_x / res)) : 0;
        const int cols = res > 0.0f ? static_cast<int>(std::lround(msg.info.length_y / res)) : 0;
        const auto height = layer(msg, height_layer_, rows, cols);
        if (height.empty()) {
            status_ = "no layer '" + height_layer_ + "'";
            next_surface_->upload({});
            next_lines_->upload({});
            return;
        }
        status_.clear();
        auto color = use_layer_color_ ? layer(msg, color_layer_, rows, cols) : std::vector<float>{};
        if (use_layer_color_ && color.empty()) {
            status_ = "no layer '" + color_layer_ + "'";
        }
        const int outer = static_cast<int>(msg.outer_start_index);
        const int inner = static_cast<int>(msg.inner_start_index);
        // Unwrapped (i, j) to buffer index: grid_map's circular buffer starts at the start indices.
        auto at = [&](const std::vector<float>& data, int i, int j) {
            const int bi = (i + outer) % rows;
            const int bj = (j + inner) % cols;
            return data[static_cast<std::size_t>(bj) * rows + bi];
        };
        float lo = min_, hi = max_;
        if (!color.empty() && autocompute_) {
            lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
            for (int i = 0; i < rows; ++i) {
                for (int j = 0; j < cols; ++j) {
                    const float z = at(height, i, j), c = at(color, i, j);
                    if (std::isfinite(z) && std::isfinite(c)) {
                        lo = std::min(lo, c), hi = std::max(hi, c);
                    }
                }
            }
        }
        const float cx = static_cast<float>(msg.info.pose.position.x + msg.info.length_x / 2.0);
        const float cy = static_cast<float>(msg.info.pose.position.y + msg.info.length_y / 2.0);
        auto z = [&](int i, int j) {
            return i < 0 || j < 0 || i >= rows || j >= cols ? std::numeric_limits<float>::quiet_NaN()
                                                             : at(height, i, j);
        };
        std::vector<MeshVertex> vertices;
        std::vector<std::int32_t> index(static_cast<std::size_t>(rows) * cols, -1);
        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < cols; ++j) {
                const float h = z(i, j);
                if (!std::isfinite(h)) {
                    continue;
                }
                // x grows as i falls, y as j falls.
                auto slope = [&](float before, float after) {
                    if (std::isfinite(before) && std::isfinite(after)) {
                        return (before - after) / (2.0f * res);
                    }
                    if (std::isfinite(before)) {
                        return (before - h) / res;
                    }
                    if (std::isfinite(after)) {
                        return (h - after) / res;
                    }
                    return 0.0f;
                };
                const Vec3 n = Vec3(-slope(z(i - 1, j), z(i + 1, j)), -slope(z(i, j - 1), z(i, j + 1)), 1.0f)
                                 .normalized();
                Rgba c = color_;
                if (!color.empty()) {
                    const float v = at(color, i, j);
                    const float t = std::isfinite(v) ? (v - lo) / std::max(hi - lo, 1e-6f) : 0.0f;
                    c = rainbow_ ? rainbow(1.0f - t) : Rgba{ t, t, t, 1.0f };
                }
                const ColorVertex cv = colorVertex(Vec3::Zero(), c);
                index[static_cast<std::size_t>(j) * rows + i] = static_cast<std::int32_t>(vertices.size());
                vertices.push_back({ cx - (i + 0.5f) * res, cy - (j + 0.5f) * res, h, n.x(), n.y(), n.z(),
                                     cv.r, cv.g, cv.b, 255 });
            }
        }
        auto id = [&](int i, int j) {
            return i >= rows || j >= cols ? -1 : index[static_cast<std::size_t>(j) * rows + i];
        };
        std::vector<std::uint32_t> triangles;
        std::vector<ColorVertex> lines;
        const Rgba line_color{ 0.0f, 0.0f, 0.0f, 0.6f };
        auto line = [&](std::int32_t a, std::int32_t b) {
            const auto& va = vertices[a];
            const auto& vb = vertices[b];
            lines.push_back(colorVertex(Vec3(va.x, va.y, va.z + 0.005f), line_color));
            lines.push_back(colorVertex(Vec3(vb.x, vb.y, vb.z + 0.005f), line_color));
        };
        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < cols; ++j) {
                const auto a = id(i, j), b = id(i + 1, j), c = id(i, j + 1), d = id(i + 1, j + 1);
                if (a >= 0 && b >= 0 && c >= 0 && d >= 0) {
                    triangles.insert(triangles.end(),
                                     { static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b),
                                       static_cast<std::uint32_t>(c), static_cast<std::uint32_t>(c),
                                       static_cast<std::uint32_t>(b), static_cast<std::uint32_t>(d) });
                }
                if (a >= 0 && b >= 0) {
                    line(a, b);
                }
                if (a >= 0 && c >= 0) {
                    line(a, c);
                }
            }
        }
        next_surface_->upload(triangles.empty() ? std::vector<MeshVertex>{} : vertices, triangles);
        next_lines_->upload(lines);
    }

    std::string height_layer_, color_layer_;
    bool use_layer_color_, rainbow_;
    Rgba color_;
    float alpha_;
    bool grid_lines_, autocompute_;
    float min_, max_;
    bool dirty_ = false;
    grid_map_msgs::msg::GridMap::SharedPtr pending_, msg_;
    Placement placement_, next_placement_;
    std::unique_ptr<GpuBuffer<MeshVertex>> surface_, next_surface_;
    std::unique_ptr<GpuBuffer<ColorVertex>> lines_, next_lines_;
};

} // namespace

std::unique_ptr<Display> makeGridMap(const YAML::Node& cfg)
{
    return std::make_unique<GridMapDisplay>(cfg);
}

} // namespace toolkit_gui

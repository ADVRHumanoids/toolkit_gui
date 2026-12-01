// RViz's Map: an OccupancyGrid as a coloured square at its origin, patched by OccupancyGridUpdate
// (Nav2 costmaps publish both).
#include "displays/display.hpp"

#include <imgui.h>
#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include <array>

namespace toolkit_gui {

namespace {

using Palette = std::array<std::array<std::uint8_t, 4>, 256>;

// RViz's palettes, indexed by the cell value as uint8 (-1, unknown, is 255).
Palette makePalette(const std::string& scheme)
{
    Palette p{};
    for (int i = 0; i < 256; ++i) {
        const auto v = static_cast<std::uint8_t>(i);
        p[i] = { v, v, v, 255 };
    }
    if (scheme == "raw") {
        return p;
    }
    // Out of range values: green, then red to yellow.
    for (int i = 101; i <= 127; ++i) {
        p[i] = { 0, 255, 0, 255 };
    }
    for (int i = 128; i <= 254; ++i) {
        p[i] = { 255, static_cast<std::uint8_t>(255 * (i - 128) / (254 - 128)), 0, 255 };
    }
    p[255] = { 0x70, 0x89, 0x86, 255 };
    if (scheme == "costmap") {
        p[0] = { 0, 0, 0, 0 };
        for (int i = 1; i <= 98; ++i) {
            const auto v = static_cast<std::uint8_t>(255 * i / 100);
            p[i] = { v, 0, static_cast<std::uint8_t>(255 - v), 255 };
        }
        p[99] = { 0, 255, 255, 255 };  // inscribed
        p[100] = { 255, 0, 255, 255 }; // lethal
    } else { // map: free white, occupied black
        for (int i = 0; i <= 100; ++i) {
            const auto v = static_cast<std::uint8_t>(255 - 255 * i / 100);
            p[i] = { v, v, v, 255 };
        }
    }
    return p;
}

constexpr const char* kSchemes[] = { "map", "costmap", "raw" };

class MapDisplay : public Display
{
  public:
    explicit MapDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , update_topic_(get<std::string>(cfg, "update_topic", ""))
      , scheme_(get<std::string>(cfg, "color_scheme", "map"))
      , alpha_(get<float>(cfg, "alpha", 0.7f))
      , z_(get<float>(cfg, "z_offset", 0.0f))
      , border_(get<bool>(cfg, "border", false))
      , border_color_(toRgba(cfg["border_color"], { 0.5f, 0.5f, 0.5f, 1.0f }))
      , palette_(makePalette(scheme_))
    {
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pending_) {
                grid_ = std::move(pending_);
                next_placement_ = Placement{ grid_->header.frame_id, grid_->header.stamp };
                has_next_ = true;
                dirty_ = true;
            }
            for (const auto& u : updates_) {
                dirty_ |= patch(*u);
            }
            updates_.clear();
        }
        if (!grid_) {
            return;
        }
        // The shown grid stays until the next one is placed: no blinking while its TF comes (a
        // costmap in odom, stamped now, waits for the next map -> odom).
        if (has_next_ && next_placement_.place(ctx)) {
            placement_ = next_placement_;
            info_ = grid_->info;
            has_next_ = false;
        }
        const auto& info = info_;
        if (dirty_ && !has_next_) {
            dirty_ = false;
            if (info.width == 0 || info.height == 0 || grid_->data.size() != std::size_t{ info.width } * info.height) {
                status_ = "malformed: " + std::to_string(info.width) + " x " + std::to_string(info.height) +
                          " cells, " + std::to_string(grid_->data.size()) + " values";
                texture_.reset();
                return;
            }
            status_.clear();
            std::vector<std::uint8_t> rgba(grid_->data.size() * 4);
            for (std::size_t k = 0; k < grid_->data.size(); ++k) {
                const auto& c = palette_[static_cast<std::uint8_t>(grid_->data[k])];
                std::copy(c.begin(), c.end(), rgba.begin() + static_cast<std::ptrdiff_t>(k * 4));
            }
            if (!texture_) {
                texture_ = std::make_unique<GpuTexture>();
            }
            texture_->upload(static_cast<int>(info.width), static_cast<int>(info.height), rgba);
        }
        if (!texture_) {
            if (has_next_) {
                status_ = "waiting for TF " + ctx.fixed_frame + " <- " + next_placement_.frame;
            }
            return;
        }
        if (!placement_.place(ctx)) {
            status_ = "no TF " + ctx.fixed_frame + " <- " + placement_.frame;
            return;
        }
        const auto& o = info.origin;
        const Iso origin = Eigen::Translation3f(o.position.x, o.position.y, o.position.z + z_) *
                           Eigen::Quaternionf(o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z);
        Mat4 model = (placement_.fixed_T_frame * origin).matrix();
        model.block<4, 1>(0, 0) *= info.width * info.resolution;
        model.block<4, 1>(0, 1) *= info.height * info.resolution;
        scene.image(*texture_, model, alpha_);
        if (border_) {
            if (!border_buffer_) {
                border_buffer_ = std::make_unique<GpuBuffer<ColorVertex>>();
                border_buffer_->upload({ colorVertex(Vec3(0, 0, 0), border_color_), colorVertex(Vec3(1, 0, 0), border_color_),
                                         colorVertex(Vec3(1, 1, 0), border_color_),
                                         colorVertex(Vec3(0, 1, 0), border_color_) });
            }
            scene.colored(*border_buffer_, GL_LINE_LOOP, model, 2.0f);
        }
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        // Costmaps and map servers latch the grid.
        sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
          topic_, qos(rclcpp::QoS(1).transient_local()), [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
              received();
              std::lock_guard<std::mutex> lock(mutex_);
              pending_ = std::move(msg);
              updates_.clear();
          });
        if (!update_topic_.empty()) {
            update_sub_ = node->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
              update_topic_, rclcpp::QoS(10), [this](map_msgs::msg::OccupancyGridUpdate::SharedPtr msg) {
                  std::lock_guard<std::mutex> lock(mutex_);
                  updates_.push_back(std::move(msg));
              });
        }
    }

    void clear() override
    {
        update_sub_.reset();
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.reset();
        grid_.reset();
        updates_.clear();
        has_next_ = false;
        texture_.reset();
    }

    void settings() override
    {
        if (grid_) {
            const auto& i = grid_->info;
            ImGui::TextDisabled("%u x %u cells of %.3f m, %s", i.width, i.height, i.resolution,
                                placement_.frame.c_str());
        }
        ImGui::TextDisabled("updates: %s", update_topic_.empty() ? "(none)" : update_topic_.c_str());
        if (ImGui::BeginCombo("color scheme", scheme_.c_str())) {
            for (const char* s : kSchemes) {
                if (ImGui::Selectable(s, scheme_ == s)) {
                    scheme_ = s;
                    palette_ = makePalette(scheme_);
                    dirty_ = true;
                }
            }
            ImGui::EndCombo();
        }
        ImGui::SliderFloat("alpha", &alpha_, 0.0f, 1.0f);
        ImGui::DragFloat("z offset (m)", &z_, 0.005f);
        ImGui::Checkbox("border", &border_);
        if (border_) {
            ImGui::SameLine();
            if (colorEdit("border color", border_color_)) {
                border_buffer_.reset();
            }
        }
    }

  private:
    // Writes an update into the grid; false if it lies outside (an update of an older grid).
    // Under mutex_.
    bool patch(const map_msgs::msg::OccupancyGridUpdate& u)
    {
        if (!grid_ || u.x < 0 || u.y < 0 || u.data.size() != std::size_t{ u.width } * u.height ||
            u.x + u.width > grid_->info.width || u.y + u.height > grid_->info.height) {
            return false;
        }
        for (std::uint32_t row = 0; row < u.height; ++row) {
            std::copy_n(u.data.begin() + static_cast<std::ptrdiff_t>(row * u.width), u.width,
                        grid_->data.begin() +
                          static_cast<std::ptrdiff_t>((u.y + row) * grid_->info.width + u.x));
        }
        return true;
    }

    std::string update_topic_, scheme_;
    float alpha_, z_;
    bool border_;
    Rgba border_color_;
    std::unique_ptr<GpuBuffer<ColorVertex>> border_buffer_; // the unit square's outline
    Palette palette_;
    bool dirty_ = false;
    rclcpp::SubscriptionBase::SharedPtr update_sub_;
    nav_msgs::msg::OccupancyGrid::SharedPtr pending_, grid_;
    std::vector<map_msgs::msg::OccupancyGridUpdate::SharedPtr> updates_;
    Placement placement_, next_placement_; // shown, and of grid_ until placed
    nav_msgs::msg::MapMetaData info_;     // of the shown texture
    bool has_next_ = false;
    std::unique_ptr<GpuTexture> texture_;
};

} // namespace

std::unique_ptr<Display> makeMap(const YAML::Node& cfg)
{
    return std::make_unique<MapDisplay>(cfg);
}

} // namespace toolkit_gui

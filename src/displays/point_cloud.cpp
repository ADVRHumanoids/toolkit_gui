// RViz PointCloud2: Points / Flat Squares / Boxes / Spheres, FlatColor / AxisColor (z) / Intensity, decay.
#include "displays/display.hpp"

#include <imgui.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cmath>
#include <cstring>
#include <deque>
#include <limits>

namespace toolkit_gui {

namespace {

float readField(const std::uint8_t* p, std::uint8_t datatype)
{
    using sensor_msgs::msg::PointField;
    switch (datatype) {
        case PointField::INT8: return static_cast<float>(*reinterpret_cast<const std::int8_t*>(p));
        case PointField::UINT8: return static_cast<float>(*p);
        case PointField::INT16: {
            std::int16_t v;
            std::memcpy(&v, p, sizeof(v));
            return static_cast<float>(v);
        }
        case PointField::UINT16: {
            std::uint16_t v;
            std::memcpy(&v, p, sizeof(v));
            return static_cast<float>(v);
        }
        case PointField::INT32: {
            std::int32_t v;
            std::memcpy(&v, p, sizeof(v));
            return static_cast<float>(v);
        }
        case PointField::UINT32: {
            std::uint32_t v;
            std::memcpy(&v, p, sizeof(v));
            return static_cast<float>(v);
        }
        case PointField::FLOAT64: {
            double v;
            std::memcpy(&v, p, sizeof(v));
            return static_cast<float>(v);
        }
        default: {
            float v;
            std::memcpy(&v, p, sizeof(v));
            return v;
        }
    }
}

class PointCloudDisplay : public Display
{
  public:
    explicit PointCloudDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , channel_(get<std::string>(cfg, "channel", "intensity"))
      , decay_(get<float>(cfg, "decay", 0.0f))
      , size_m_(get<float>(cfg, "size", 0.05f))
      , size_px_(get<float>(cfg, "pixels", 2.0f))
      , autocompute_(get<bool>(cfg, "autocompute", true))
      , min_(get<float>(cfg, "min", 0.0f))
      , max_(get<float>(cfg, "max", 255.0f))
    {
        const auto style = get<std::string>(cfg, "style", "flat_squares");
        style_ = style == "points" ? 0 : style == "boxes" ? 2 : style == "spheres" ? 3 : 1;
        const auto color = get<std::string>(cfg, "color_transformer", "flat");
        style_cfg_.color = color == "axis"        ? CloudColor::Axis
                           : color == "intensity" ? CloudColor::Intensity
                                                  : CloudColor::Flat;
        style_cfg_.flat = toRgba(cfg["color"], { 1, 1, 1, 1 });
        style_cfg_.alpha = get<float>(cfg, "alpha", 1.0f);
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& item : inbox_) {
                items_.push_back(std::move(item));
            }
            inbox_.clear();
        }
        if (items_.empty()) {
            return;
        }
        const double newest = items_.back().stamp;
        if (decay_ <= 0.0f) {
            // The newest placed cloud stays until a newer one is placed: no blinking while its TF
            // comes.
            std::size_t keep = items_.size() - 1;
            for (std::size_t k = items_.size(); k-- > 0;) {
                if (items_[k].placement.place(ctx)) {
                    keep = k;
                    break;
                }
            }
            items_.erase(items_.begin(), items_.begin() + static_cast<std::ptrdiff_t>(keep));
        } else {
            while (items_.size() > 1 && items_.front().stamp < newest - decay_) {
                items_.pop_front();
            }
        }
        float lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
        std::size_t points = 0, unplaced = 0;
        for (auto& item : items_) {
            if (!item.cpu.empty()) {
                item.buffer = std::make_unique<GpuBuffer<CloudVertex>>();
                item.buffer->upload(item.cpu);
                item.cpu = {};
            }
            if (!item.placement.place(ctx)) {
                ++unplaced;
                continue;
            }
            points += item.buffer->count();
            if (style_cfg_.color == CloudColor::Axis) {
                for (int k = 0; k < 8; ++k) {
                    const Vec3 corner((k & 1) ? item.hi.x() : item.lo.x(), (k & 2) ? item.hi.y() : item.lo.y(),
                                      (k & 4) ? item.hi.z() : item.lo.z());
                    const float z = (item.placement.fixed_T_frame * corner).z();
                    lo = std::min(lo, z), hi = std::max(hi, z);
                }
            } else {
                lo = std::min(lo, item.value_lo), hi = std::max(hi, item.value_hi);
            }
        }
        status_ = std::to_string(points) + " points in " + std::to_string(items_.size() - unplaced) +
                  " clouds" +
                  (unplaced ? ", " + std::to_string(unplaced) + " waiting for TF " + ctx.fixed_frame +
                                " <- " + items_.back().placement.frame
                            : "");
        CloudStyle style = style_cfg_;
        if (autocompute_ && lo <= hi) {
            style.min = lo, style.max = hi;
        } else {
            style.min = min_, style.max = max_;
        }
        style.world_size = style_ != 0;
        style.sphere = style_ == 3;
        style.size = style.world_size ? size_m_ : size_px_;
        for (const auto& item : items_) {
            if (item.placement.placed_in == ctx.fixed_frame) {
                scene.cloud(*item.buffer, item.placement.fixed_T_frame.matrix(), style);
            }
        }
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
          topic_, qos(rclcpp::QoS(5)),
          [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { convert(*msg); });
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        inbox_.clear();
        items_.clear();
    }

    void restart() override { items_.clear(); }

    void settings() override
    {
        ImGui::Combo("style", &style_, "Points\0Flat Squares\0Boxes (squares)\0Spheres\0");
        if (style_ == 0) {
            ImGui::SliderFloat("size (px)", &size_px_, 1.0f, 20.0f);
        } else {
            ImGui::DragFloat("size (m)", &size_m_, 0.005f, 0.001f, 5.0f);
        }
        int color = static_cast<int>(style_cfg_.color);
        if (ImGui::Combo("color", &color, "FlatColor\0AxisColor (z)\0Intensity\0")) {
            style_cfg_.color = static_cast<CloudColor>(color);
        }
        if (style_cfg_.color == CloudColor::Flat) {
            colorEdit("flat color", style_cfg_.flat);
        } else {
            ImGui::Checkbox("autocompute bounds", &autocompute_);
            if (!autocompute_) {
                ImGui::DragFloatRange2("bounds", &min_, &max_, 0.1f);
            }
        }
        ImGui::SliderFloat("alpha", &style_cfg_.alpha, 0.0f, 1.0f);
        ImGui::DragFloat("decay (s)", &decay_, 0.5f, 0.0f, 600.0f);
    }

  private:
    struct Item
    {
        Placement placement;
        double stamp = 0.0;
        std::vector<CloudVertex> cpu; // until uploaded
        std::unique_ptr<GpuBuffer<CloudVertex>> buffer;
        Vec3 lo, hi; // bounds in the cloud frame
        float value_lo = 0.0f, value_hi = 0.0f;
    };

    // Callback thread.
    void convert(const sensor_msgs::msg::PointCloud2& msg)
    {
        received();
        int ox = -1, oy = -1, oz = -1, ov = -1;
        std::uint8_t tx = 0, ty = 0, tz = 0, tv = 0;
        for (const auto& f : msg.fields) {
            if (f.name == "x") {
                ox = static_cast<int>(f.offset), tx = f.datatype;
            } else if (f.name == "y") {
                oy = static_cast<int>(f.offset), ty = f.datatype;
            } else if (f.name == "z") {
                oz = static_cast<int>(f.offset), tz = f.datatype;
            } else if (f.name == channel_) {
                ov = static_cast<int>(f.offset), tv = f.datatype;
            }
        }
        if (ox < 0 || oy < 0 || oz < 0) {
            return;
        }
        Item item;
        item.placement = Placement{ msg.header.frame_id, msg.header.stamp };
        item.stamp = rclcpp::Time(msg.header.stamp).seconds();
        const std::size_t n = static_cast<std::size_t>(msg.width) * msg.height;
        item.cpu.reserve(n);
        item.lo = Vec3::Constant(std::numeric_limits<float>::max());
        item.hi = Vec3::Constant(std::numeric_limits<float>::lowest());
        item.value_lo = std::numeric_limits<float>::max();
        item.value_hi = std::numeric_limits<float>::lowest();
        for (std::uint32_t row = 0; row < msg.height; ++row) {
            const std::uint8_t* base = msg.data.data() + static_cast<std::size_t>(row) * msg.row_step;
            for (std::uint32_t col = 0; col < msg.width; ++col) {
                const std::uint8_t* p = base + static_cast<std::size_t>(col) * msg.point_step;
                const Vec3 v(readField(p + ox, tx), readField(p + oy, ty), readField(p + oz, tz));
                if (!v.allFinite()) {
                    continue;
                }
                const float value = ov >= 0 ? readField(p + ov, tv) : 0.0f;
                item.cpu.push_back({ v.x(), v.y(), v.z(), value });
                item.lo = item.lo.cwiseMin(v);
                item.hi = item.hi.cwiseMax(v);
                item.value_lo = std::min(item.value_lo, value);
                item.value_hi = std::max(item.value_hi, value);
            }
        }
        if (item.cpu.empty()) {
            return;
        }
        const bool back = wentBack(msg.header.stamp);
        std::lock_guard<std::mutex> lock(mutex_);
        if (back) {
            inbox_.clear();
        }
        inbox_.push_back(std::move(item));
        if (inbox_.size() > 100) {
            inbox_.pop_front();
        }
    }

    std::string channel_;
    float decay_, size_m_, size_px_;
    bool autocompute_;
    float min_, max_;
    int style_ = 1;
    CloudStyle style_cfg_;
    std::deque<Item> inbox_, items_;
};

} // namespace

std::unique_ptr<Display> makePointCloud(const YAML::Node& cfg)
{
    return std::make_unique<PointCloudDisplay>(cfg);
}

} // namespace toolkit_gui

// AugmentedReality: point clouds projected onto a camera image (Image or CompressedImage), in the
// image's pane. Each cloud goes through TF: camera at the image's stamp, cloud at its own, both in
// the fixed frame. Intrinsics and distortion (plumb_bob, rational_polynomial, equidistant) come
// from CameraInfo, scaled to the decoded image's size.
//
// Points hidden behind nearer ones (a lidar sees around what the camera sees) are found with a
// depth test: a point is hidden if, within occlusion_window pixels, points nearer by over 5 % lie
// both above and below it.
// Calibration check: the image's edges with the clouds' depth edges (the near side of a jump in
// depth) in magenta; with the right extrinsics they lie on each other.
// Coloured cloud: the clouds in the 3D view, each point with the image's colour where the camera
// sees it, grey elsewhere.
#include "displays/image.hpp"

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <array>
#include <numeric>

namespace toolkit_gui {

namespace {

using Rgb = std::array<std::uint8_t, 3>;

Rgb toRgb(float r, float g, float b)
{
    auto c = [](float v) { return static_cast<std::uint8_t>(255.0f * std::clamp(v, 0.0f, 1.0f)); };
    return { c(r), c(g), c(b) };
}

// matplotlib's colormaps at 33 knots, linearly interpolated (within 6/255).
constexpr std::uint8_t kTurbo[33][3] = {
    { 48, 18, 59 }, { 57, 42, 115 }, { 64, 64, 162 }, { 68, 86, 199 }, { 70, 107, 227 }, { 70, 128, 246 },
    { 66, 148, 255 }, { 55, 168, 250 }, { 40, 188, 235 }, { 28, 205, 216 }, { 24, 221, 194 }, { 31, 233, 175 },
    { 50, 242, 152 }, { 78, 249, 125 }, { 109, 254, 98 }, { 139, 255, 75 }, { 164, 252, 60 }, { 185, 246, 53 },
    { 205, 236, 52 }, { 223, 223, 55 }, { 238, 207, 58 }, { 248, 190, 57 }, { 253, 172, 52 }, { 254, 150, 43 },
    { 251, 126, 33 }, { 244, 102, 23 }, { 235, 80, 14 }, { 223, 63, 8 }, { 208, 47, 5 }, { 190, 33, 2 },
    { 169, 22, 1 }, { 146, 11, 1 }, { 122, 4, 3 }
};
constexpr std::uint8_t kViridis[33][3] = {
    { 68, 1, 84 }, { 71, 13, 96 }, { 72, 24, 106 }, { 72, 35, 116 }, { 71, 45, 123 }, { 69, 55, 129 },
    { 66, 64, 134 }, { 62, 73, 137 }, { 59, 82, 139 }, { 55, 91, 141 }, { 51, 99, 141 }, { 47, 107, 142 },
    { 44, 114, 142 }, { 41, 122, 142 }, { 38, 130, 142 }, { 35, 137, 142 }, { 33, 145, 140 }, { 31, 152, 139 },
    { 31, 160, 136 }, { 34, 167, 133 }, { 40, 174, 128 }, { 50, 182, 122 }, { 63, 188, 115 }, { 78, 195, 107 },
    { 94, 201, 98 }, { 112, 207, 87 }, { 132, 212, 75 }, { 152, 216, 62 }, { 173, 220, 48 }, { 194, 223, 35 },
    { 216, 226, 25 }, { 236, 229, 27 }, { 253, 231, 37 }
};
constexpr std::uint8_t kInferno[33][3] = {
    { 0, 0, 4 }, { 4, 3, 18 }, { 11, 7, 36 }, { 21, 11, 55 }, { 33, 12, 74 }, { 47, 10, 91 },
    { 61, 9, 101 }, { 74, 12, 107 }, { 87, 16, 110 }, { 100, 21, 110 }, { 113, 25, 110 }, { 125, 30, 109 },
    { 138, 34, 106 }, { 151, 39, 102 }, { 163, 44, 97 }, { 176, 49, 91 }, { 188, 55, 84 }, { 199, 62, 76 },
    { 210, 70, 68 }, { 219, 80, 59 }, { 228, 90, 49 }, { 235, 102, 40 }, { 241, 115, 29 }, { 246, 128, 19 },
    { 249, 142, 9 }, { 251, 157, 7 }, { 252, 172, 17 }, { 251, 188, 33 }, { 249, 203, 53 }, { 245, 219, 76 },
    { 242, 234, 105 }, { 243, 246, 138 }, { 252, 255, 164 }
};

Rgb lookup(const std::uint8_t (&table)[33][3], float x)
{
    const float f = std::clamp(x, 0.0f, 1.0f) * 32.0f;
    const int k = std::min(static_cast<int>(f), 31);
    const float t = f - static_cast<float>(k);
    Rgb out;
    for (int i = 0; i < 3; ++i) {
        out[i] = static_cast<std::uint8_t>(std::lround(table[k][i] + t * (table[k + 1][i] - table[k][i])));
    }
    return out;
}

Rgb turbo(float x) { return lookup(kTurbo, x); }
Rgb viridis(float x) { return lookup(kViridis, x); }
Rgb inferno(float x) { return lookup(kInferno, x); }

enum Color
{
    kDepth = 0,
    kIntensity,
    kHeight,
    kFlat
};
constexpr const char* kColors[] = { "depth", "intensity", "height", "flat" };
constexpr const char* kStyles[] = { "points", "lines" };

// A received cloud: points in its frame, the channel value, and the scan line of each.
struct Cloud
{
    std::string frame;
    rclcpp::Time stamp;
    std::vector<CloudVertex> points;
    std::vector<std::uint32_t> line; // the ring field; or the row, organized; or 0
};

Cloud readCloud(const sensor_msgs::msg::PointCloud2& msg, const std::string& channel)
{
    int ox = -1, oy = -1, oz = -1, ov = -1, oring = -1;
    std::uint8_t tx = 0, ty = 0, tz = 0, tv = 0, tring = 0;
    for (const auto& f : msg.fields) {
        const int off = static_cast<int>(f.offset);
        if (f.name == "x") {
            ox = off, tx = f.datatype;
        } else if (f.name == "y") {
            oy = off, ty = f.datatype;
        } else if (f.name == "z") {
            oz = off, tz = f.datatype;
        } else if (f.name == "ring") {
            oring = off, tring = f.datatype;
        }
        if (f.name == channel) {
            ov = off, tv = f.datatype;
        }
    }
    Cloud c;
    c.frame = msg.header.frame_id;
    c.stamp = msg.header.stamp;
    if (ox < 0 || oy < 0 || oz < 0) {
        return c;
    }
    c.points.reserve(static_cast<std::size_t>(msg.width) * msg.height);
    c.line.reserve(c.points.capacity());
    for (std::uint32_t row = 0; row < msg.height; ++row) {
        const std::uint8_t* base = msg.data.data() + static_cast<std::size_t>(row) * msg.row_step;
        for (std::uint32_t col = 0; col < msg.width; ++col) {
            const std::uint8_t* p = base + static_cast<std::size_t>(col) * msg.point_step;
            const float x = readField(p + ox, tx), y = readField(p + oy, ty), z = readField(p + oz, tz);
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                continue;
            }
            c.points.push_back({ x, y, z, ov >= 0 ? readField(p + ov, tv) : 0.0f });
            c.line.push_back(oring >= 0 ? static_cast<std::uint32_t>(readField(p + oring, tring)) : row);
        }
    }
    return c;
}

// The CameraInfo next to an image topic: <namespace>/camera_info.
std::string infoTopic(std::string topic)
{
    const std::string compressed = "/compressed";
    if (topic.size() > compressed.size() && topic.compare(topic.size() - compressed.size(), compressed.size(), compressed) == 0) {
        topic.resize(topic.size() - compressed.size());
    }
    const auto slash = topic.find_last_of('/');
    return (slash == std::string::npos ? std::string() : topic.substr(0, slash)) + "/camera_info";
}

bool compressedTopic(const YAML::Node& cfg)
{
    const auto topic = get<std::string>(cfg, "topic", "");
    const std::string suffix = "/compressed";
    const bool by_name = topic.size() >= suffix.size() && topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) == 0;
    return get<bool>(cfg, "compressed", by_name);
}

class AugmentedRealityDisplay : public ImageDisplay
{
  public:
    explicit AugmentedRealityDisplay(const YAML::Node& cfg)
      : ImageDisplay(cfg, compressedTopic(cfg))
      , info_topic_(get<std::string>(cfg, "camera_info", infoTopic(get<std::string>(cfg, "topic", ""))))
      , channel_(get<std::string>(cfg, "channel", "intensity"))
      , size_(get<float>(cfg, "size", 3.0f))
      , size_by_distance_(get<bool>(cfg, "size_by_distance", false))
      , color_autoscale_(get<bool>(cfg, "color_autoscale", true))
      , color_min_(get<float>(cfg, "color_min", 0.0f))
      , color_max_(get<float>(cfg, "color_max", 10.0f))
      , flat_(toRgba(cfg["flat_color"], { 1.0f, 1.0f, 0.0f, 1.0f }))
      , alpha_(get<float>(cfg, "alpha", 1.0f))
      , show_occluded_(get<bool>(cfg, "show_occluded", false))
      , window_(get<int>(cfg, "occlusion_window", 7))
      , calibration_(get<bool>(cfg, "calibration", false))
      , wipe_(get<bool>(cfg, "wipe", false))
      , rectified_(get<bool>(cfg, "rectified", false))
      , colored_cloud_(get<bool>(cfg, "colored_cloud", false))
      , unseen_(get<bool>(cfg, "colored_cloud_unseen", true))
      , cloud_size_(get<float>(cfg, "colored_cloud_size", 3.0f))
    {
        const auto color = get<std::string>(cfg, "color", "depth");
        const auto style = get<std::string>(cfg, "style", "points");
        for (int k = 0; k < 4; ++k) {
            color_ = color == kColors[k] ? k : color_;
        }
        style_ = style == kStyles[1] ? 1 : 0;
        if (cfg["clouds"]) {
            for (const auto& c : cfg["clouds"]) {
                clouds_.push_back({ c.as<std::string>(), {} });
            }
        }
        std::snprintf(info_buf_, sizeof(info_buf_), "%s", info_topic_.c_str());
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        ImageDisplay::subscribe(node);
        node_ = node;
        info_sub_ = node->create_subscription<sensor_msgs::msg::CameraInfo>(
          info_topic_, rclcpp::QoS(1).best_effort(), [this](sensor_msgs::msg::CameraInfo::SharedPtr msg) {
              std::lock_guard<std::mutex> lock(mutex_);
              info_in_ = msg;
          });
        for (std::size_t k = 0; k < clouds_.size(); ++k) {
            clouds_[k].sub.reset();
            if (clouds_[k].topic.empty()) {
                continue;
            }
            clouds_[k].sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
              clouds_[k].topic, rclcpp::SensorDataQoS(), [this, k](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                  Cloud c = readCloud(*msg, channel_);
                  std::lock_guard<std::mutex> lock(mutex_);
                  if (k < clouds_.size()) {
                      clouds_[k].in = std::move(c);
                  }
              });
        }
    }

    void clear() override
    {
        ImageDisplay::clear();
        info_sub_.reset();
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& c : clouds_) {
            c.sub.reset();
            c.in.reset();
            c.cloud.reset();
            c.colored.clear();
            c.buffer.reset();
            c.placed_in.clear();
        }
        info_in_.reset();
        info_.reset();
        overlay_.reset();
        edges_.reset();
    }

    void settings() override
    {
        ImageDisplay::settings();
        ImGui::SeparatorText("augmented reality");
        bool resubscribe = false;
        if (ImGui::InputText("camera_info", info_buf_, sizeof(info_buf_), ImGuiInputTextFlags_EnterReturnsTrue)) {
            info_topic_ = info_buf_;
            resubscribe = true;
        }
        for (std::size_t k = 0; k < clouds_.size(); ++k) {
            ImGui::PushID(static_cast<int>(k));
            char buf[256];
            std::snprintf(buf, sizeof(buf), "%s", clouds_[k].topic.c_str());
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.65f);
            if (ImGui::InputText("##cloud", buf, sizeof(buf), ImGuiInputTextFlags_EnterReturnsTrue)) {
                clouds_[k].topic = buf;
                resubscribe = true;
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("x")) {
                remove_ = static_cast<int>(k);
            }
            ImGui::SameLine();
            ImGui::TextDisabled("cloud");
            ImGui::PopID();
        }
        if (ImGui::SmallButton("+ cloud")) {
            std::lock_guard<std::mutex> lock(mutex_);
            clouds_.push_back({});
        }
        if (remove_ >= 0) {
            resubscribe = true;
        }
        if (resubscribe && node_) {
            // The callbacks index clouds_: drop them all first.
            clear();
            if (remove_ >= 0) {
                std::lock_guard<std::mutex> lock(mutex_);
                clouds_.erase(clouds_.begin() + remove_);
                remove_ = -1;
            }
            subscribe(node_);
        }
        bool changed = ImGui::Checkbox("calibration check", &calibration_);
        if (!calibration_) {
            changed |= ImGui::Combo("style##ar", &style_, "points\0lines\0");
            changed |= ImGui::Combo("color##ar", &color_, "depth\0intensity\0height (fixed frame z)\0flat\0");
            if (color_ == kFlat) {
                changed |= colorEdit("flat color", flat_);
            } else {
                changed |= ImGui::Checkbox("autoscale colors", &color_autoscale_);
                if (!color_autoscale_) {
                    changed |= ImGui::DragFloatRange2("color range", &color_min_, &color_max_, 0.05f);
                }
            }
            changed |= ImGui::SliderFloat("size (px)", &size_, 1.0f, 12.0f);
            if (style_ == 0) {
                changed |= ImGui::Checkbox("size by distance", &size_by_distance_);
            }
            changed |= ImGui::SliderFloat("alpha##ar", &alpha_, 0.05f, 1.0f);
            changed |= ImGui::Checkbox("show occluded points (dimmed)", &show_occluded_);
        }
        changed |= ImGui::SliderInt("occlusion window (px)", &window_, 1, 31);
        changed |= ImGui::Checkbox("rectified image (CameraInfo P, no distortion)", &rectified_);
        ImGui::Checkbox("wipe (drag over the image)", &wipe_);
        changed |= ImGui::Checkbox("coloured cloud in the 3D view", &colored_cloud_);
        if (colored_cloud_) {
            changed |= ImGui::Checkbox("unseen points (grey)", &unseen_);
            ImGui::SliderFloat("3D point size (px)", &cloud_size_, 1.0f, 10.0f);
        }
        need_ |= changed;
    }

    void framed() override
    {
        need_ = true;
        edges_dirty_ = true;
    }

    void update(Scene& scene, const Context& ctx) override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (info_in_) {
                info_ = std::move(info_in_);
                need_ = true;
            }
            for (auto& c : clouds_) {
                if (c.in) {
                    c.cloud = std::move(c.in);
                    c.in.reset();
                    need_ = true;
                }
            }
        }
        if (need_ && frame_.ok) {
            need_ = false;
            compose(ctx);
        }
        if (!colored_cloud_) {
            return;
        }
        CloudStyle style;
        style.color = CloudColor::Rgb;
        style.size = cloud_size_;
        for (auto& c : clouds_) {
            if (!c.colored.empty()) {
                c.buffer = std::make_unique<GpuBuffer<CloudVertex>>();
                c.buffer->upload(c.colored);
                c.colored = {};
            }
            if (c.buffer && c.placed_in == ctx.fixed_frame) {
                scene.cloud(*c.buffer, c.fixed_T_cloud.matrix(), style);
            }
        }
    }

    void over(ImVec2 min, ImVec2 size) override
    {
        // Drawn at the pane's size: dots and lines stay crisp, sized in screen pixels.
        const int ow = static_cast<int>(size.x), oh = static_cast<int>(size.y);
        if (ow != out_w_ || oh != out_h_) {
            out_w_ = ow, out_h_ = oh;
            need_ = true;
        }
        if (!overlay_) {
            return;
        }
        ImDrawList* list = ImGui::GetWindowDrawList();
        const float split = wipe_ ? split_ : 0.0f;
        const ImVec2 a(min.x + split * size.x, min.y), b(min.x + size.x, min.y + size.y);
        auto id = [](const GpuTexture& t) { return (ImTextureID)(std::intptr_t)t.id(); };
        if (calibration_ && edges_) {
            list->AddImage(id(*edges_), a, b, ImVec2(split, 0.0f), ImVec2(1.0f, 1.0f));
        }
        list->AddImage(id(*overlay_), a, b, ImVec2(split, 0.0f), ImVec2(1.0f, 1.0f));
        if (!wipe_) {
            return;
        }
        // The split follows the mouse dragged over the image.
        ImGui::SetCursorScreenPos(min);
        ImGui::InvisibleButton("##wipe", size);
        if (ImGui::IsItemActive()) {
            split_ = std::clamp((ImGui::GetIO().MousePos.x - min.x) / size.x, 0.0f, 1.0f);
        }
        const float x = min.x + split_ * size.x;
        list->AddLine(ImVec2(x, min.y), ImVec2(x, min.y + size.y), IM_COL32_WHITE, 2.0f);
        list->AddCircleFilled(ImVec2(x, min.y + size.y / 2.0f), 7.0f, IM_COL32_WHITE);
    }

  private:
    struct Projected
    {
        float u, v, z, value;
        std::uint32_t line;
        std::uint32_t cloud;
        std::uint32_t index; // in its cloud
    };

    // Projects the clouds into the image and draws them into overlay_ (and the edges for the
    // calibration check). Render thread.
    void compose(const Context& ctx)
    {
        const int w = frame_.width, h = frame_.height;
        // The overlay's size: the pane's (until the pane is drawn: the image's).
        const int ow = out_w_ > 0 ? out_w_ : w, oh = out_h_ > 0 ? out_h_ : h;
        const float su = static_cast<float>(ow) / w, sv = static_cast<float>(oh) / h;
        const auto fail = [&](const std::string& why) {
            status_ = frame_.description + "; " + why;
            overlay_.reset();
        };
        if (!info_) {
            fail("waiting for " + info_topic_);
            return;
        }
        const auto& ci = *info_;
        const double sx = ci.width ? static_cast<double>(w) / ci.width : 1.0;
        const double sy = ci.height ? static_cast<double>(h) / ci.height : 1.0;
        const bool use_p = rectified_ && ci.p[0] != 0.0;
        const double fx = (use_p ? ci.p[0] : ci.k[0]) * sx, fy = (use_p ? ci.p[5] : ci.k[4]) * sy;
        const double cx = (use_p ? ci.p[2] : ci.k[2]) * sx, cy = (use_p ? ci.p[6] : ci.k[5]) * sy;
        if (fx <= 0.0 || fy <= 0.0) {
            fail("camera_info without intrinsics");
            return;
        }
        std::vector<double> d = use_p ? std::vector<double>{} : ci.d;
        const std::string model = ci.distortion_model;
        const bool fisheye = model == "equidistant";
        d.resize(fisheye ? 4 : 8, 0.0);
        // Points far out of the view MUST NOT fold back into it through the distortion.
        const double bx = 1.3 * std::max(cx, w - cx) / fx, by = 1.3 * std::max(cy, h - cy) / fy;

        const std::string cam_frame = frame_.frame_id.empty() ? ci.header.frame_id : frame_.frame_id;
        auto lookup = [&](const std::string& frame, const rclcpp::Time& stamp) {
            auto t = ctx.tf->lookup(ctx.fixed_frame, frame, stamp);
            return t ? t : ctx.tf->lookup(ctx.fixed_frame, frame, stamp, true);
        };
        const auto fixed_T_cam = lookup(cam_frame, frame_.stamp);
        if (!fixed_T_cam) {
            fail("no TF " + ctx.fixed_frame + " <- " + cam_frame);
            return;
        }
        std::vector<Projected> proj;
        std::string missing;
        for (std::size_t k = 0; k < clouds_.size(); ++k) {
            if (!clouds_[k].cloud) {
                continue;
            }
            const Cloud& c = *clouds_[k].cloud;
            const auto fixed_T_cloud = lookup(c.frame, c.stamp);
            if (!fixed_T_cloud) {
                missing += " " + c.frame;
                continue;
            }
            const Iso cam_T_cloud = fixed_T_cam->inverse() * *fixed_T_cloud;
            clouds_[k].fixed_T_cloud = *fixed_T_cloud;
            clouds_[k].placed_in = ctx.fixed_frame;
            for (std::size_t i = 0; i < c.points.size(); ++i) {
                const auto& pt = c.points[i];
                const Vec3 p = cam_T_cloud * Vec3(pt.x, pt.y, pt.z);
                if (p.z() < 0.05f) {
                    continue;
                }
                double x = p.x() / p.z(), y = p.y() / p.z();
                if (std::abs(x) > bx || std::abs(y) > by) {
                    continue;
                }
                if (fisheye) {
                    const double r = std::hypot(x, y), th = std::atan(r), t2 = th * th;
                    const double thd = th * (1 + t2 * (d[0] + t2 * (d[1] + t2 * (d[2] + t2 * d[3]))));
                    const double s = r > 1e-9 ? thd / r : 1.0;
                    x *= s, y *= s;
                } else if (!d.empty()) {
                    const double r2 = x * x + y * y, r4 = r2 * r2, r6 = r4 * r2;
                    const double radial = (1 + d[0] * r2 + d[1] * r4 + d[4] * r6) / (1 + d[5] * r2 + d[6] * r4 + d[7] * r6);
                    const double xd = x * radial + 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x);
                    const double yd = y * radial + d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y;
                    x = xd, y = yd;
                }
                const float u = static_cast<float>(fx * x + cx), v = static_cast<float>(fy * y + cy);
                if (u < 0.0f || v < 0.0f || u >= w || v >= h) {
                    continue;
                }
                const float value = color_ == kIntensity ? pt.value
                                    : color_ == kHeight  ? (*fixed_T_cloud * Vec3(pt.x, pt.y, pt.z)).z()
                                                         : p.z();
                proj.push_back({ std::min(u * su, ow - 0.01f), std::min(v * sv, oh - 0.01f), p.z(), value, c.line[i], static_cast<std::uint32_t>(k), static_cast<std::uint32_t>(i) });
            }
        }

        // Depth test. A point is hidden if nearer points lie both above and below it within the
        // window: an occluder covers it. Nearer points on one side only (the ground in front of
        // it, at a grazing angle) do not hide it.
        const int r = window_ / 2;
        const std::size_t pixels = static_cast<std::size_t>(ow) * oh;
        std::vector<float> above(pixels, std::numeric_limits<float>::infinity()), below(above);
        std::vector<float> far(calibration_ ? pixels : 0, 0.0f);
        for (const auto& p : proj) {
            const int u = static_cast<int>(p.u), v = static_cast<int>(p.v);
            for (int y = std::max(v - r, 0); y <= std::min(v + r, oh - 1); ++y) {
                for (int x = std::max(u - r, 0); x <= std::min(u + r, ow - 1); ++x) {
                    const std::size_t i = static_cast<std::size_t>(y) * ow + x;
                    // p is above the pixels below it, below the pixels above it.
                    if (y > v) {
                        above[i] = std::min(above[i], p.z);
                    } else if (y < v) {
                        below[i] = std::min(below[i], p.z);
                    }
                    if (calibration_) {
                        far[i] = std::max(far[i], p.z);
                    }
                }
            }
        }
        auto pixel = [&](const Projected& p) { return static_cast<std::size_t>(p.v) * ow + static_cast<std::size_t>(p.u); };
        std::vector<std::uint8_t> visible(proj.size());
        std::size_t hidden = 0;
        for (std::size_t k = 0; k < proj.size(); ++k) {
            const std::size_t i = pixel(proj[k]);
            const float z = proj[k].z;
            visible[k] = z <= above[i] * 1.05f + 0.05f || z <= below[i] * 1.05f + 0.05f;
            hidden += !visible[k];
        }

        if (colored_cloud_) {
            colorClouds(proj, visible, su, sv);
        }

        std::vector<std::uint8_t> rgba(static_cast<std::size_t>(ow) * oh * 4, 0);
        auto disc = [&](float cu, float cv, float radius, Rgb c, std::uint8_t a) {
            const int x0 = std::max(static_cast<int>(cu - radius), 0), x1 = std::min(static_cast<int>(cu + radius), ow - 1);
            const int y0 = std::max(static_cast<int>(cv - radius), 0), y1 = std::min(static_cast<int>(cv + radius), oh - 1);
            const float r2 = std::max(radius * radius, 0.25f);
            for (int y = y0; y <= y1; ++y) {
                for (int x = x0; x <= x1; ++x) {
                    const float dx = x + 0.5f - cu, dy = y + 0.5f - cv;
                    if (dx * dx + dy * dy <= r2 || radius < 0.75f) {
                        std::uint8_t* q = rgba.data() + (static_cast<std::size_t>(y) * ow + x) * 4;
                        q[0] = c[0], q[1] = c[1], q[2] = c[2], q[3] = a;
                    }
                }
            }
        };

        if (calibration_) {
            // The near side of each jump in depth.
            std::size_t edges = 0;
            for (std::size_t k = 0; k < proj.size(); ++k) {
                if (visible[k] && far[pixel(proj[k])] > proj[k].z * 1.2f + 0.2f) {
                    disc(proj[k].u, proj[k].v, size_ / 2.0f + 0.5f, { 255, 40, 220 }, 255);
                    ++edges;
                }
            }
            if (edges_dirty_) {
                edges_dirty_ = false;
                makeEdges();
            }
            status_ = frame_.description + "; " + std::to_string(edges) + " depth edge points" +
                      (missing.empty() ? "" : "; no TF for" + missing);
        } else {
            float lo = color_min_, hi = color_max_;
            if (color_autoscale_) {
                lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
                for (std::size_t k = 0; k < proj.size(); ++k) {
                    if (visible[k]) {
                        lo = std::min(lo, proj[k].value), hi = std::max(hi, proj[k].value);
                    }
                }
            }
            const float span = hi > lo ? hi - lo : 1.0f;
            auto color = [&](const Projected& p) {
                const float t = (p.value - lo) / span;
                return color_ == kFlat      ? toRgb(flat_.r, flat_.g, flat_.b)
                       : color_ == kDepth   ? turbo(t)
                       : color_ == kHeight  ? viridis(t)
                                            : inferno(t);
            };
            const auto alpha = static_cast<std::uint8_t>(255.0f * alpha_);
            const auto dim = static_cast<std::uint8_t>(255.0f * alpha_ * 0.35f);
            if (style_ == 1) {
                // Scan lines: consecutive points of a line, in message order; broken at jumps.
                std::vector<std::size_t> order(proj.size());
                std::iota(order.begin(), order.end(), 0);
                std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
                    return proj[a].cloud != proj[b].cloud ? proj[a].cloud < proj[b].cloud : proj[a].line < proj[b].line;
                });
                const float gap = std::max(0.04f * ow, 6.0f * size_);
                for (std::size_t n = 1; n < order.size(); ++n) {
                    const Projected &a = proj[order[n - 1]], &b = proj[order[n]];
                    const bool shown = visible[order[n - 1]] && visible[order[n]];
                    if (a.cloud != b.cloud || a.line != b.line || std::abs(a.z - b.z) > 0.1f * std::min(a.z, b.z) ||
                        std::hypot(a.u - b.u, a.v - b.v) > gap || (!shown && !show_occluded_)) {
                        continue;
                    }
                    const int steps = static_cast<int>(std::hypot(a.u - b.u, a.v - b.v)) + 1;
                    const Rgb c = color(a);
                    for (int s = 0; s <= steps; ++s) {
                        const float t = static_cast<float>(s) / steps;
                        disc(a.u + t * (b.u - a.u), a.v + t * (b.v - a.v), size_ / 2.0f, c, shown ? alpha : dim);
                    }
                }
            } else {
                // Far first: near points on top.
                std::vector<std::size_t> order(proj.size());
                std::iota(order.begin(), order.end(), 0);
                std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return proj[a].z > proj[b].z; });
                for (const std::size_t k : order) {
                    if (!visible[k] && !show_occluded_) {
                        continue;
                    }
                    const Projected& p = proj[k];
                    // Sized by distance: size at 3 m.
                    const float radius = size_by_distance_ ? std::clamp(size_ * 1.5f / p.z, 0.5f, 2.0f * size_) : size_ / 2.0f;
                    disc(p.u, p.v, radius, color(p), visible[k] ? alpha : dim);
                }
            }
            char range[96] = "";
            if (color_ != kFlat && lo <= hi) {
                std::snprintf(range, sizeof(range), ", %s %.2f to %.2f", kColors[color_], lo, hi);
            }
            status_ = frame_.description + "; " + std::to_string(proj.size() - hidden) + " points" +
                      (hidden ? " (" + std::to_string(hidden) + " occluded)" : "") + range +
                      (missing.empty() ? "" : "; no TF for" + missing);
        }
        if (!overlay_) {
            overlay_ = std::make_unique<GpuTexture>();
        }
        overlay_->upload(ow, oh, rgba);
    }

    // Each cloud's points with the image's colour (packed for CloudColor::Rgb) where the camera
    // sees them; grey, or dropped, elsewhere.
    void colorClouds(const std::vector<Projected>& proj, const std::vector<std::uint8_t>& visible, float su, float sv)
    {
        constexpr float kGrey = 110.0f * 65536.0f + 110.0f * 256.0f + 110.0f;
        std::vector<std::vector<float>> color(clouds_.size());
        for (std::size_t k = 0; k < clouds_.size(); ++k) {
            if (clouds_[k].cloud) {
                color[k].assign(clouds_[k].cloud->points.size(), -1.0f);
            }
        }
        for (std::size_t n = 0; n < proj.size(); ++n) {
            if (!visible[n]) {
                continue;
            }
            const Projected& p = proj[n];
            const int x = std::min(static_cast<int>(p.u / su), frame_.width - 1);
            const int y = std::min(static_cast<int>(p.v / sv), frame_.height - 1);
            const std::size_t i = static_cast<std::size_t>(y) * frame_.width + x;
            // One channel: grey, as the pane shows it.
            const std::vector<std::uint8_t>& rgba = frame_.rgba.empty() ? grey_ : frame_.rgba;
            if (rgba.size() < (i + 1) * 4) {
                continue;
            }
            color[p.cloud][p.index] = rgba[i * 4] * 65536.0f + rgba[i * 4 + 1] * 256.0f + rgba[i * 4 + 2];
        }
        for (std::size_t k = 0; k < clouds_.size(); ++k) {
            Source& c = clouds_[k];
            c.colored.clear();
            c.buffer.reset();
            if (!c.cloud) {
                continue;
            }
            c.colored.reserve(c.cloud->points.size());
            for (std::size_t i = 0; i < c.cloud->points.size(); ++i) {
                if (color[k][i] >= 0.0f || unseen_) {
                    CloudVertex v = c.cloud->points[i];
                    v.value = color[k][i] >= 0.0f ? color[k][i] : kGrey;
                    c.colored.push_back(v);
                }
            }
        }
    }

    // The image's edges (Sobel), grey on black, for the calibration check.
    void makeEdges()
    {
        const int w = frame_.width, h = frame_.height;
        std::vector<float> g(static_cast<std::size_t>(w) * h, 0.0f);
        for (std::size_t i = 0; i < g.size(); ++i) {
            if (!frame_.rgba.empty()) {
                const std::uint8_t* p = frame_.rgba.data() + i * 4;
                g[i] = 0.299f * p[0] + 0.587f * p[1] + 0.114f * p[2];
            } else if (!frame_.values.empty() && std::isfinite(frame_.values[i])) {
                g[i] = frame_.values[i];
            }
        }
        float peak = 1e-6f;
        std::vector<float> mag(g.size(), 0.0f);
        for (int y = 1; y + 1 < h; ++y) {
            for (int x = 1; x + 1 < w; ++x) {
                auto at = [&](int dx, int dy) { return g[static_cast<std::size_t>(y + dy) * w + x + dx]; };
                const float gx = at(1, -1) + 2 * at(1, 0) + at(1, 1) - at(-1, -1) - 2 * at(-1, 0) - at(-1, 1);
                const float gy = at(-1, 1) + 2 * at(0, 1) + at(1, 1) - at(-1, -1) - 2 * at(0, -1) - at(1, -1);
                const float m = std::hypot(gx, gy);
                mag[static_cast<std::size_t>(y) * w + x] = m;
                peak = std::max(peak, m);
            }
        }
        std::vector<std::uint8_t> rgba(g.size() * 4, 255);
        for (std::size_t i = 0; i < g.size(); ++i) {
            // Strong edges saturate: a quarter of the peak is white.
            const auto v = static_cast<std::uint8_t>(30.0f + 225.0f * std::min(4.0f * mag[i] / peak, 1.0f));
            rgba[i * 4] = rgba[i * 4 + 1] = rgba[i * 4 + 2] = v;
        }
        if (!edges_) {
            edges_ = std::make_unique<GpuTexture>();
        }
        edges_->upload(w, h, rgba);
    }

    struct Source
    {
        std::string topic;
        rclcpp::SubscriptionBase::SharedPtr sub;
        std::optional<Cloud> in;    // under mutex_
        std::optional<Cloud> cloud; // render thread
        // The coloured cloud: to upload, uploaded, and its pose at the last compose.
        std::vector<CloudVertex> colored;
        std::unique_ptr<GpuBuffer<CloudVertex>> buffer;
        Iso fixed_T_cloud = Iso::Identity();
        std::string placed_in;
    };

    rclcpp::Node::SharedPtr node_;
    std::string info_topic_;
    char info_buf_[256] = {};
    rclcpp::SubscriptionBase::SharedPtr info_sub_;
    sensor_msgs::msg::CameraInfo::SharedPtr info_in_, info_; // in: under mutex_
    std::vector<Source> clouds_;
    int remove_ = -1;
    std::string channel_;
    int color_ = kDepth;
    int style_ = 0; // kStyles
    float size_;
    bool size_by_distance_, color_autoscale_;
    float color_min_, color_max_;
    Rgba flat_;
    float alpha_;
    bool show_occluded_;
    int window_;
    bool calibration_, wipe_, rectified_;
    bool colored_cloud_, unseen_;
    float cloud_size_;
    float split_ = 0.5f;
    bool need_ = false, edges_dirty_ = true;
    int out_w_ = 0, out_h_ = 0; // the overlay's size: the pane's image, last frame
    std::unique_ptr<GpuTexture> overlay_, edges_;
};

} // namespace

std::unique_ptr<Display> makeAugmentedReality(const YAML::Node& cfg)
{
    return std::make_unique<AugmentedRealityDisplay>(cfg);
}

} // namespace toolkit_gui

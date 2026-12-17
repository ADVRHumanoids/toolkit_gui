// RViz's Image: a sensor_msgs/Image or CompressedImage in its own pane (an ImGui window), fit to
// it with the image's aspect ratio. A pane floats, or is tiled around the 3D view (Tiling): drag it
// to a side or a corner of the view, or onto a tiled pane, and drop it there.
//
// Image encodings: rgb8, rgba8, bgr8 (8UC3), bgra8 (8UC4), mono8 (8UC1), mono16 (16UC1), 32FC1.
// CompressedImage: JPEG and PNG (image_transport's compressed), and compressedDepth (PNG after a
// 12-byte header; 32FC1 as quantized inverse depth). One-channel 16-bit and float values are
// grey from min (black) to max (white), the image's own range with autoscale.
#pragma once

#include "displays/display.hpp"

#include <imgui.h>
#include <imgui_internal.h>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace toolkit_gui {

inline constexpr const char* kSides[] = { "floating", "left",     "right",       "top",         "bottom",
                                    "top-left", "top-right", "bottom-left", "bottom-right" };
inline constexpr float kDrag = 8.0f; // pixels a tiled pane is dragged before it floats

// A received image, decoded: colour as RGBA, or one channel of values to show grey.
struct Frame
{
    int width = 0, height = 0;
    std::vector<std::uint8_t> rgba;
    std::vector<float> values;
    std::string description; // or why it is not shown
    rclcpp::Time stamp;
    std::string frame_id;
    bool ok = false;
};

Frame fromRaw(const sensor_msgs::msg::Image& img);
Frame fromCompressed(const sensor_msgs::msg::CompressedImage& img);

// Subclasses (Camera) draw over the image: framed(), update(), over().
class ImageDisplay : public Display
{
  public:
    ImageDisplay(const YAML::Node& cfg, bool compressed)
      : Display(cfg)
      , compressed_(compressed)
      , autoscale_(get<bool>(cfg, "autoscale", true))
      , min_(get<float>(cfg, "min", 0.0f))
      , max_(get<float>(cfg, "max", 1.0f))
      , width_(get<float>(cfg, "width", 400.0f))
      , size_(width_, width_ * aspect_)
    {
        const auto tile = get<std::string>(cfg, "tile", "floating");
        for (int k = 0; k < kSideCount; ++k) {
            if (tile == kSides[k]) {
                preset_side_ = static_cast<Side>(k);
            }
        }
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (pending_) {
                frame_ = std::move(*pending_);
                pending_.reset();
                dirty_ = true;
                framed();
            }
        }
        if (dirty_) {
            dirty_ = false;
            upload();
        }
        update(scene, ctx);
        pane(ctx);
    }

  protected:
    // A new frame_ was taken. Render thread.
    virtual void framed() {}
    // Before the pane is drawn, each frame; it MAY draw in the 3D view. Render thread.
    virtual void update(Scene& scene, const Context& ctx)
    {
        (void)scene;
        (void)ctx;
    }
    // Over the image, drawn at min (screen) with size, inside the pane's window.
    virtual void over(ImVec2 min, ImVec2 size)
    {
        (void)min;
        (void)size;
    }

    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        // Best effort takes reliable publishers too. Decoded here, off the render thread.
        if (compressed_) {
            sub_ = node->create_subscription<sensor_msgs::msg::CompressedImage>(
              topic_, qos(rclcpp::SensorDataQoS()), [this](sensor_msgs::msg::CompressedImage::SharedPtr msg) {
                  received();
                  Frame f = fromCompressed(*msg);
                  f.stamp = msg->header.stamp, f.frame_id = msg->header.frame_id;
                  hand(std::move(f));
              });
        } else {
            sub_ = node->create_subscription<sensor_msgs::msg::Image>(
              topic_, qos(rclcpp::SensorDataQoS()), [this](sensor_msgs::msg::Image::SharedPtr msg) {
                  received();
                  Frame f = fromRaw(*msg);
                  f.stamp = msg->header.stamp, f.frame_id = msg->header.frame_id;
                  hand(std::move(f));
              });
        }
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_.reset();
        frame_ = Frame{};
        texture_.reset();
        status_.clear();
    }

    void settings() override
    {
        int side = static_cast<int>(side_);
        if (ImGui::Combo("tile", &side, kSides, kSideCount)) {
            request_ = static_cast<Side>(side);
            request_float_ = side == 0;
        }
        ImGui::TextDisabled("16-bit and float values: black at min, white at max");
        dirty_ |= ImGui::Checkbox("autoscale", &autoscale_);
        if (!autoscale_) {
            dirty_ |= ImGui::DragFloatRange2("range", &min_, &max_, 0.01f);
        }
    }

    void hand(Frame frame)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_ = std::move(frame);
    }

    // The frame into the texture; values mapped to grey with the current range.
    void upload()
    {
        status_ = frame_.description;
        if (!frame_.ok) {
            texture_.reset();
            return;
        }
        const std::vector<std::uint8_t>* rgba = &frame_.rgba;
        grey_.clear();
        if (!frame_.values.empty()) {
            float lo = min_, hi = max_;
            if (autoscale_) {
                lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
                for (const float v : frame_.values) {
                    if (std::isfinite(v)) {
                        lo = std::min(lo, v), hi = std::max(hi, v);
                    }
                }
                status_ += lo <= hi ? " (" + std::to_string(lo) + " to " + std::to_string(hi) + ")" : " (no finite value)";
            }
            const float span = hi > lo ? hi - lo : 1.0f;
            grey_.assign(frame_.values.size() * 4, 255);
            for (std::size_t k = 0; k < frame_.values.size(); ++k) {
                const float v = frame_.values[k];
                // NaN, inf: black.
                const auto g = std::isfinite(v) ? static_cast<std::uint8_t>(255.0f * std::clamp((v - lo) / span, 0.0f, 1.0f))
                                                : std::uint8_t{ 0 };
                grey_[k * 4] = grey_[k * 4 + 1] = grey_[k * 4 + 2] = g;
            }
            rgba = &grey_;
        }
        if (!texture_) {
            texture_ = std::make_unique<GpuTexture>();
        }
        texture_->upload(frame_.width, frame_.height, *rgba);
        aspect_ = static_cast<float>(frame_.height) / static_cast<float>(frame_.width);
    }

  private:
    // The pane: in its tile, or floating. Dragged, it floats and previews where a drop tiles it.
    void pane(const Context& ctx)
    {
        const ImGuiIO& io = ImGui::GetIO();
        const float chrome = ImGui::GetFrameHeight() + 4.0f; // title bar and the 2 px padding
        const std::string id = "image:" + name_;
        Tiling* tiling = ctx.tiling;
        if (tiling && preset_side_ != Side::None) {
            // Last on its side: presets tile in display order.
            tiling->dock(id, preset_side_, 1e9f, width_, width_ * aspect_ + chrome);
            preset_side_ = Side::None;
        }
        if (tiling && request_ != Side::None) {
            tiling->dock(id, request_, 1e9f, size_.x, size_.y);
            request_ = Side::None;
        }
        if (tiling && request_float_) {
            request_float_ = false;
            float_(*tiling, id, chrome);
        }
        const auto tile = tiling ? tiling->tile(id) : std::nullopt;
        side_ = tiling ? tiling->side(id) : Side::None;
        if (tile && tile->x1 <= tile->x0) {
            return; // tiled from the next frame
        }
        if (!tile && !placed_ && !waited_) {
            waited_ = true; // first frame: the preset's panes tile; the view is known in the next
            return;
        }
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(2.0f, 2.0f));
        if (tile) {
            ImGui::SetNextWindowPos(ImVec2(tile->x0, tile->y0));
            ImGui::SetNextWindowSize(ImVec2(tile->x1 - tile->x0, tile->y1 - tile->y0));
        } else {
            if (!placed_) {
                // First shown: down the right edge of the view, in columns leftwards.
                placed_ = true;
                const float right = tiling ? tiling->view().x1 : io.DisplaySize.x;
                if (next_.y > 20.0f && next_.y + width_ * aspect_ + chrome > io.DisplaySize.y) {
                    next_ = ImVec2(next_.x + width_ + 10.0f, 20.0f);
                }
                ImGui::SetNextWindowPos(ImVec2(right - width_ - 20.0f - next_.x, next_.y));
                next_.y += width_ * aspect_ + chrome + 10.0f;
            }
            if (texture_ && !sized_) {
                // Once, with the first image's aspect ratio; then it is the user's.
                sized_ = true;
                ImGui::SetNextWindowSize(ImVec2(size_.x, size_.x * aspect_ + chrome));
            } else {
                ImGui::SetNextWindowSize(ImVec2(width_, width_ * aspect_ + chrome), ImGuiCond_FirstUseEver);
            }
        }
        const bool open = ImGui::Begin((name_ + "###" + id).c_str(), nullptr,
                                       ImGuiWindowFlags_NoScrollbar | (tile ? ImGuiWindowFlags_NoBringToFrontOnFocus : 0));
        if (tile) {
            ImGui::BringWindowToDisplayBack(ImGui::GetCurrentWindow()); // floating panes stay above
        }
        const ImVec2 size = ImGui::GetWindowSize();
        // ImGui moves this pane (a drag, not a resize): a tiled one floats; a drop tiles it.
        const ImGuiWindow* moving = GImGui->MovingWindow;
        const bool dragged = moving && moving->RootWindow == ImGui::GetCurrentWindow() &&
                             ImGui::IsMouseDragging(ImGuiMouseButton_Left, kDrag);
        if (tile && dragged) {
            float_(*tiling, id, chrome);
        } else if (tile && (std::abs(size.x - (tile->x1 - tile->x0)) > 0.5f || std::abs(size.y - (tile->y1 - tile->y0)) > 0.5f) &&
                   ImGui::IsMouseDown(ImGuiMouseButton_Left) && ImGui::IsWindowFocused()) {
            tiling->resized(id, size.x, size.y); // a resize: the pane's own size
        } else if (tile && texture_ && !sized_) {
            // Once, with the first image's aspect ratio; then it is the user's. On a side it fills.
            sized_ = true;
            if (static_cast<int>(side_) >= static_cast<int>(Side::TopLeft)) {
                tiling->resized(id, size.x, size.x * aspect_ + chrome);
            }
        }
        size_ = size;
        moving_ |= !tile && dragged;
        if (moving_ && tiling) {
            const auto target = tiling->target(io.MousePos.x, io.MousePos.y, size.x, size.y);
            if (target) {
                const Tiling::Rect& r = target->preview;
                ImDrawList* list = ImGui::GetForegroundDrawList();
                list->AddRectFilled(ImVec2(r.x0, r.y0), ImVec2(r.x1, r.y1), IM_COL32(60, 130, 230, 70));
                list->AddRect(ImVec2(r.x0, r.y0), ImVec2(r.x1, r.y1), IM_COL32(60, 130, 230, 220), 0.0f, 0, 2.0f);
            }
            if (ImGui::IsMouseReleased(ImGuiMouseButton_Left)) {
                moving_ = false;
                if (target) {
                    tiling->dock(id, target->side, target->order, size.x, size.y);
                }
            }
        }
        if (open) {
            if (ImGui::BeginPopupContextWindow()) {
                for (int k = 0; k < kSideCount; ++k) {
                    const std::string item = k == 0 ? "float" : std::string("tile ") + kSides[k];
                    if (ImGui::MenuItem(item.c_str(), nullptr, static_cast<int>(side_) == k)) {
                        if (k == 0) {
                            request_float_ = true;
                        } else {
                            request_ = static_cast<Side>(k);
                        }
                    }
                }
                ImGui::EndPopup();
            }
            const ImVec2 avail = ImGui::GetContentRegionAvail();
            if (!texture_) {
                ImGui::TextDisabled("%s", status_.empty() ? "no image yet" : status_.c_str());
            } else if (avail.x > 0.0f && avail.y > 0.0f) {
                // Letterboxed: the largest size with the image's aspect ratio.
                const ImVec2 fit = avail.y >= avail.x * aspect_ ? ImVec2(avail.x, avail.x * aspect_)
                                                                : ImVec2(avail.y / aspect_, avail.y);
                ImGui::SetCursorPos(ImVec2(ImGui::GetCursorPosX() + (avail.x - fit.x) / 2.0f,
                                           ImGui::GetCursorPosY() + (avail.y - fit.y) / 2.0f));
                const ImVec2 min = ImGui::GetCursorScreenPos();
                ImGui::Image((ImTextureID)(std::intptr_t)texture_->id(), fit);
                over(min, fit);
            }
        }
        ImGui::End();
        ImGui::PopStyleVar();
    }

    // Leaves its tile and floats at its first size, under the mouse.
    void float_(Tiling& tiling, const std::string& id, float chrome)
    {
        tiling.undock(id);
        const ImVec2 size(width_, width_ * aspect_ + chrome);
        ImGui::SetNextWindowSize(size);
        size_ = size;
    }

  protected:
    const bool compressed_;
    bool autoscale_;
    float min_, max_;
    float width_; // first pane width (pixels)
    Side side_ = Side::None;        // Tiling's, shown in the menu and settings
    Side preset_side_ = Side::None; // to tile at the first draw
    Side request_ = Side::None;     // from the menu or the settings
    bool request_float_ = false;
    std::optional<Frame> pending_; // under mutex_
    Frame frame_;
    bool dirty_ = false;
    std::unique_ptr<GpuTexture> texture_;
    std::vector<std::uint8_t> grey_; // RGBA of a one-channel frame_, as shown
    float aspect_ = 0.75f; // height / width

  private:
    ImVec2 size_; // of the pane, last frame
    bool placed_ = false, waited_ = false, sized_ = false, moving_ = false;
    static inline ImVec2 next_{ 0.0f, 20.0f }; // next floating pane's first position: x from the right, y
};

} // namespace toolkit_gui

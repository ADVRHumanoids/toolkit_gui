#pragma once

#include <map>
#include <optional>
#include <string>

namespace toolkit_gui {

// Sides and corners of the 3D view a pane (an ImGui window of a display) can be tiled on.
enum class Side
{
    None = 0,
    Left,
    Right,
    Top,
    Bottom,
    TopLeft,
    TopRight,
    BottomLeft,
    BottomRight
};
constexpr int kSideCount = 9;

// Panes tiled around the 3D view, as a tiling window manager: left and right columns at full height,
// top and bottom bands between them; the 3D view takes the rest. A side is as thick as its thickest
// pane (the user resizes them across it). A pane tiled on a side fills it: filling panes share the
// length the others leave. Resized along its side, a pane keeps that length; what panes leave is
// unused (areas()). Panes stack from the side's start against its outer edge; longer together than
// their side, they shrink to fit. Corner panes lie over the view's corners at their own size, stacked
// vertically away from the corner. Panes not drawn in a frame leave the layout from the next one.
// Render thread; coordinates are ImGui display pixels.
class Tiling
{
  public:
    struct Rect
    {
        float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
        bool contains(float x, float y) const { return x >= x0 && x < x1 && y >= y0 && y < y1; }
    };
    // Where a pane dropped at the mouse goes: a side and a slot in it, and the area to preview.
    struct Target
    {
        Side side = Side::None;
        float order = 0.0f;
        Rect preview;
    };

    // Lays out, in the workspace (the window between the side panels), the panes drawn last frame.
    void begin(const Rect& workspace);
    const Rect& view() const { return view_; }
    // The columns and bands this frame, by Side (empty where no pane is tiled; corners: empty).
    const Rect& area(Side side) const { return areas_[static_cast<int>(side)]; }
    // The pane's tile this frame, if it is tiled (empty: tiled from the next frame); marks it drawn.
    std::optional<Rect> tile(const std::string& id);
    // Where a pane (not tiled) of width x height dropped at (x, y) would be tiled; none: in the
    // middle, it floats.
    std::optional<Target> target(float x, float y, float width, float height) const;
    // Tiles a pane of width x height on a side, before the panes of higher order.
    void dock(const std::string& id, Side side, float order, float width, float height);
    void undock(const std::string& id) { panes_.erase(id); }
    Side side(const std::string& id) const
    {
        const auto pane = panes_.find(id);
        return pane == panes_.end() ? Side::None : pane->second.side;
    }
    // The user resized a tiled pane to width x height.
    void resized(const std::string& id, float width, float height);

  private:
    struct Pane
    {
        Side side = Side::None;
        float order = 0.0f;
        float width = 0.0f, height = 0.0f;
        bool drawn = true;
        bool fill = true; // along its side
    };

    std::map<std::string, Pane> panes_;
    std::map<std::string, Rect> tiles_;
    Rect workspace_, view_, areas_[kSideCount];
    float ends_[kSideCount] = {}; // where each side's stack ends
};

} // namespace toolkit_gui

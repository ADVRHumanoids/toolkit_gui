#include "tiling.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace toolkit_gui {

namespace {

constexpr float kMinView = 100.0f; // pixels the 3D view keeps across each axis
constexpr float kMinPane = 40.0f;  // pixels a pane keeps across each axis
constexpr float kZone = 0.2f;      // fraction of the view, from a side, that drops on that side
constexpr float kCorner = 0.15f;   // fraction of the view, from both sides of a corner, that drops on it

int index(Side side) { return static_cast<int>(side); }
bool corner(Side side) { return index(side) >= index(Side::TopLeft); }
// Stacked top to bottom: columns and corners.
bool vertical(Side side) { return side == Side::Left || side == Side::Right || corner(side); }
bool top(Side side) { return side == Side::TopLeft || side == Side::TopRight; }
bool left(Side side) { return side == Side::TopLeft || side == Side::BottomLeft; }

} // namespace

void Tiling::begin(const Rect& workspace)
{
    workspace_ = workspace;
    tiles_.clear();
    std::vector<std::pair<float, std::string>> sides[kSideCount];
    for (auto& [id, pane] : panes_) {
        if (pane.drawn) {
            sides[index(pane.side)].emplace_back(pane.order, id);
        }
        pane.drawn = false;
    }
    for (auto& s : sides) {
        std::sort(s.begin(), s.end());
    }
    // A side is as thick as its thickest pane.
    float t[kSideCount] = {};
    for (int s = 1; s < 5; ++s) {
        for (const auto& [order, id] : sides[s]) {
            const Pane& p = panes_.at(id);
            t[s] = std::max(t[s], std::max(vertical(p.side) ? p.width : p.height, kMinPane));
        }
    }
    // The view keeps kMinView: thicknesses scale down together.
    const float w = workspace.x1 - workspace.x0, h = workspace.y1 - workspace.y0;
    const int L = index(Side::Left), R = index(Side::Right), T = index(Side::Top), B = index(Side::Bottom);
    if (const float k = (w - kMinView) / std::max(t[L] + t[R], 1.0f); k < 1.0f) {
        t[L] *= std::max(k, 0.0f), t[R] *= std::max(k, 0.0f);
    }
    if (const float k = (h - kMinView) / std::max(t[T] + t[B], 1.0f); k < 1.0f) {
        t[T] *= std::max(k, 0.0f), t[B] *= std::max(k, 0.0f);
    }
    view_ = { workspace.x0 + t[L], workspace.y0 + t[T], workspace.x1 - t[R], workspace.y1 - t[B] };
    // Columns at full height, bands between them; corners lie over the view.
    areas_[L] = { workspace.x0, workspace.y0, workspace.x0 + t[L], workspace.y1 };
    areas_[R] = { workspace.x1 - t[R], workspace.y0, workspace.x1, workspace.y1 };
    areas_[T] = { view_.x0, workspace.y0, view_.x1, workspace.y0 + t[T] };
    areas_[B] = { view_.x0, workspace.y1 - t[B], view_.x1, workspace.y1 };
    // Each pane at its size, stacked from the side's start against its outer edge; too long
    // together, they shrink to fit.
    for (int s = 1; s < 5; ++s) {
        const Rect& a = areas_[s];
        const bool v = vertical(static_cast<Side>(s));
        const float length = v ? a.y1 - a.y0 : a.x1 - a.x0;
        float fixed = 0.0f;
        int fills = 0;
        for (const auto& [order, id] : sides[s]) {
            const Pane& p = panes_.at(id);
            p.fill ? ++fills : (fixed += std::max(v ? p.height : p.width, kMinPane), 0);
        }
        const float share = fills > 0 ? std::max((length - fixed) / fills, kMinPane) : 0.0f;
        const float total = fixed + share * fills;
        const float k = total > length ? length / total : 1.0f;
        float at = v ? a.y0 : a.x0;
        for (const auto& [order, id] : sides[s]) {
            const Pane& p = panes_.at(id);
            const float along = (p.fill ? share : std::max(v ? p.height : p.width, kMinPane)) * k;
            const float across = std::min(std::max(v ? p.width : p.height, kMinPane), t[s]);
            Rect r;
            switch (static_cast<Side>(s)) {
                case Side::Left: r = { a.x0, at, a.x0 + across, at + along }; break;
                case Side::Right: r = { a.x1 - across, at, a.x1, at + along }; break;
                case Side::Top: r = { at, a.y0, at + along, a.y0 + across }; break;
                default: r = { at, a.y1 - across, at + along, a.y1 }; break;
            }
            tiles_[id] = r;
            at += along;
        }
        ends_[s] = at;
    }
    // Corners: at most half the view each way; stacked away from the corner.
    const float vw = view_.x1 - view_.x0, vh = view_.y1 - view_.y0;
    for (int s = index(Side::TopLeft); s < kSideCount; ++s) {
        const Side side = static_cast<Side>(s);
        float at = top(side) ? view_.y0 : view_.y1;
        for (const auto& [order, id] : sides[s]) {
            const Pane& p = panes_.at(id);
            const float pw = std::clamp(p.width, kMinPane, std::max(vw / 2.0f, kMinPane));
            const float ph = std::clamp(p.height, kMinPane, std::max(vh / 2.0f, kMinPane));
            const float x0 = left(side) ? view_.x0 : view_.x1 - pw;
            tiles_[id] = top(side) ? Rect{ x0, at, x0 + pw, at + ph } : Rect{ x0, at - ph, x0 + pw, at };
            at += top(side) ? ph : -ph;
        }
        ends_[s] = at;
        areas_[s] = {};
    }
}

std::optional<Tiling::Rect> Tiling::tile(const std::string& id)
{
    const auto pane = panes_.find(id);
    if (pane == panes_.end()) {
        return std::nullopt;
    }
    pane->second.drawn = true;
    const auto tile = tiles_.find(id);
    if (tile == tiles_.end()) {
        return Rect{}; // tiled from the next frame: empty
    }
    return tile->second;
}

std::optional<Tiling::Target> Tiling::target(float x, float y, float width, float height) const
{
    if (!workspace_.contains(x, y)) {
        return std::nullopt;
    }
    // On a tiled pane: before or after it, in its half.
    for (const auto& [id, r] : tiles_) {
        if (!r.contains(x, y)) {
            continue;
        }
        const Pane& p = panes_.at(id);
        Target t{ p.side, p.order, r };
        if (vertical(p.side)) {
            const float mid = (r.y0 + r.y1) / 2.0f;
            // Bottom corners stack upwards: the lower half is before.
            const bool before = (y < mid) == !(corner(p.side) && !top(p.side));
            t.order += before ? -0.5f : 0.5f;
            (y < mid ? t.preview.y1 : t.preview.y0) = mid;
        } else {
            const float mid = (r.x0 + r.x1) / 2.0f;
            t.order += x < mid ? -0.5f : 0.5f;
            (x < mid ? t.preview.x1 : t.preview.x0) = mid;
        }
        return t;
    }
    const Rect& v = view_;
    const float vw = std::max(v.x1 - v.x0, 1.0f), vh = std::max(v.y1 - v.y0, 1.0f);
    // Near a corner of the view: last in that corner.
    const float fx = (x - v.x0) / vw, fy = (y - v.y0) / vh;
    if (v.contains(x, y) && std::min(fx, 1.0f - fx) < kCorner && std::min(fy, 1.0f - fy) < kCorner) {
        const Side side = fy < 0.5f ? (fx < 0.5f ? Side::TopLeft : Side::TopRight)
                                    : (fx < 0.5f ? Side::BottomLeft : Side::BottomRight);
        const float pw = std::clamp(width, kMinPane, vw / 2.0f), ph = std::clamp(height, kMinPane, vh / 2.0f);
        const float at = ends_[index(side)];
        const float x0 = left(side) ? v.x0 : v.x1 - pw;
        Target t{ side, 1e9f, top(side) ? Rect{ x0, at, x0 + pw, std::min(at + ph, v.y1) }
                                        : Rect{ x0, std::max(at - ph, v.y0), x0 + pw, at } };
        return t;
    }
    // In a side's unused area, or near a side of the view: last on that side.
    Side side = Side::None;
    for (int s = 1; s < 5; ++s) {
        if (areas_[s].contains(x, y)) {
            side = static_cast<Side>(s);
        }
    }
    if (side == Side::None) {
        const float d[] = { fx, 1.0f - fx, fy, 1.0f - fy };
        const int k = static_cast<int>(std::min_element(std::begin(d), std::end(d)) - std::begin(d));
        if (d[k] > kZone) {
            return std::nullopt;
        }
        side = static_cast<Side>(k + 1);
    }
    // The preview: the pane, at its thickness, along the whole side (it fills what the others leave).
    const Rect& a = areas_[index(side)];
    const Rect& ws = workspace_;
    const float across = std::max(std::min(vertical(side) ? width : height, 0.5f * (vertical(side) ? vw : vh)),
                                  vertical(side) ? a.x1 - a.x0 : a.y1 - a.y0);
    Target t{ side, 1e9f, {} };
    switch (side) {
        case Side::Left: t.preview = { ws.x0, ws.y0, ws.x0 + across, ws.y1 }; break;
        case Side::Right: t.preview = { ws.x1 - across, ws.y0, ws.x1, ws.y1 }; break;
        case Side::Top: t.preview = { v.x0, ws.y0, v.x1, ws.y0 + across }; break;
        default: t.preview = { v.x0, ws.y1 - across, v.x1, ws.y1 }; break;
    }
    return t;
}

void Tiling::dock(const std::string& id, Side side, float order, float width, float height)
{
    if (side == Side::None) {
        undock(id);
        return;
    }
    panes_[id] = Pane{ side, order, width, height, true, true };
    // Orders 0, 1, ...: the next drop between two panes is at k + 0.5.
    std::vector<std::pair<float, std::string>> same;
    for (const auto& [other, p] : panes_) {
        if (p.side == side) {
            same.emplace_back(p.order, other);
        }
    }
    std::sort(same.begin(), same.end());
    for (std::size_t k = 0; k < same.size(); ++k) {
        panes_[same[k].second].order = static_cast<float>(k);
    }
}

void Tiling::resized(const std::string& id, float width, float height)
{
    const auto pane = panes_.find(id);
    if (pane == panes_.end()) {
        return;
    }
    Pane& p = pane->second;
    if (const auto tile = tiles_.find(id); tile != tiles_.end() && p.side != Side::None && !corner(p.side)) {
        // Resized along its side: it keeps that length.
        const Rect& r = tile->second;
        p.fill &= std::abs(vertical(p.side) ? height - (r.y1 - r.y0) : width - (r.x1 - r.x0)) <= 0.5f;
    }
    p.width = width;
    p.height = height;
}

} // namespace toolkit_gui

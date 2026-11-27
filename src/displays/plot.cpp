// Plot: time series of numeric fields of any topics (GenericSubscription + introspection), one
// ImPlot chart per display, in the Plots window. Series options:
//   label, topic, field (path into the message), type (optional: discovered from the graph),
//   sigma (a variance field: ±sigmas·√variance band) or std (a standard deviation field),
//   sigmas (default 1), scale and offset (y = value·scale + offset), transform (sqrt | yaw: field
//   is a quaternion | deg), when (a field: samples where it is non-zero; prefix '!' for zero),
//   style (line | scatter | stairs), color, max_rate (Hz, default 200).
//   constant: a horizontal line at that value instead (a bound: χ² gate, 0), no topic.
// Time: the header stamp when the message has one, else the receive time.
#include "displays/display.hpp"
#include "field.hpp"

#include <imgui.h>
#include <implot.h>
#include <rclcpp/generic_subscription.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>

namespace toolkit_gui {

namespace {

// ImPlot's Deep colormap: series colours in order (the ImPlot context does not exist yet).
Rgba palette(int i)
{
    static const unsigned char c[8][3] = { { 76, 114, 176 }, { 221, 132, 82 }, { 85, 168, 104 }, { 196, 78, 82 },
                                           { 129, 114, 179 }, { 147, 120, 96 }, { 218, 139, 195 }, { 140, 140, 140 } };
    const auto& k = c[i % 8];
    return { k[0] / 255.0f, k[1] / 255.0f, k[2] / 255.0f, 1.0f };
}

// Shared by every plot: the time origin, the newest sample, the shown window, pause.
struct Timeline
{
    std::mutex mutex;
    double origin = std::numeric_limits<double>::quiet_NaN(); // s
    double latest = 0.0; // s after the origin
    float window = 30.0f; // s shown
    bool paused = false;
};

Timeline& timeline()
{
    static Timeline t;
    return t;
}

// Seconds after the origin (the first sample of any plot).
double relative(double stamp)
{
    Timeline& t = timeline();
    std::lock_guard<std::mutex> lock(t.mutex);
    if (std::isnan(t.origin)) {
        t.origin = stamp;
    }
    const double x = stamp - t.origin;
    t.latest = std::max(t.latest, x);
    return x;
}

class PlotDisplay : public Display
{
  public:
    explicit PlotDisplay(const YAML::Node& cfg)
      : Display(cfg)
      , height_(get<float>(cfg, "height", 180.0f))
      , history_(get<double>(cfg, "history", 300.0))
      , y_label_(get<std::string>(cfg, "y_label", ""))
    {
        has_topic_ = false;
        int i = 0;
        for (const auto& s : cfg["series"]) {
            Series series;
            series.label = get<std::string>(s, "label", "series " + std::to_string(i));
            series.topic = get<std::string>(s, "topic", "");
            series.type = get<std::string>(s, "type", "");
            series.field = get<std::string>(s, "field", "");
            series.sigma = get<std::string>(s, "sigma", "");
            series.std = get<std::string>(s, "std", "");
            series.offset = get<double>(s, "offset", 0.0);
            if (s["constant"]) {
                series.constant = s["constant"].as<double>();
            }
            series.sigmas = get<double>(s, "sigmas", 1.0);
            series.scale = get<double>(s, "scale", 1.0);
            series.transform = get<std::string>(s, "transform", "");
            series.when = get<std::string>(s, "when", "");
            series.style = get<std::string>(s, "style", "line");
            series.min_dt = 1.0 / std::max(1.0, get<double>(s, "max_rate", 200.0));
            series.color = toRgba(s["color"], palette(i));
            series_.push_back(std::move(series));
            ++i;
        }
    }

    bool hasOverlay() const override { return true; }

    void overlay(const Context& ctx) override
    {
        connect(ctx);
        Timeline& tl = timeline();
        double latest;
        float window;
        bool paused;
        {
            std::lock_guard<std::mutex> lock(tl.mutex);
            latest = tl.latest, window = tl.window, paused = tl.paused;
        }
        // No child window: ImPlot's would capture the wheel, which scrolls the Plots window.
        if (!ImPlot::BeginPlot(name_.c_str(), ImVec2(-1, height_), ImPlotFlags_NoChild)) {
            return;
        }
        ImPlot::SetupAxes("t (s)", y_label_.empty() ? nullptr : y_label_.c_str(), ImPlotAxisFlags_None,
                          ImPlotAxisFlags_AutoFit | ImPlotAxisFlags_RangeFit);
        if (!paused) {
            ImPlot::SetupAxisLimits(ImAxis_X1, latest - window, latest, ImGuiCond_Always);
        }
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& s : series_) {
            if (s.constant) {
                ImPlot::SetNextLineStyle(ImVec4(s.color.r, s.color.g, s.color.b, 0.8f));
                ImPlot::PlotInfLines(s.label.c_str(), &*s.constant, 1, ImPlotInfLinesFlags_Horizontal);
                continue;
            }
            if (s.x.empty()) {
                continue;
            }
            // ImPlot needs contiguous arrays.
            s.xs.assign(s.x.begin(), s.x.end());
            s.ys.assign(s.y.begin(), s.y.end());
            const int n = static_cast<int>(s.xs.size());
            const ImVec4 col(s.color.r, s.color.g, s.color.b, 1.0f);
            if (!s.lo.empty()) {
                s.los.assign(s.lo.begin(), s.lo.end());
                s.his.assign(s.hi.begin(), s.hi.end());
                ImPlot::SetNextFillStyle(col, 0.25f);
                ImPlot::PlotShaded(s.label.c_str(), s.xs.data(), s.los.data(), s.his.data(), n);
            }
            if (s.style == "scatter") {
                ImPlot::SetNextMarkerStyle(ImPlotMarker_Circle, 3.0f, col, IMPLOT_AUTO, col);
                ImPlot::PlotScatter(s.label.c_str(), s.xs.data(), s.ys.data(), n);
            } else if (s.style == "stairs") {
                ImPlot::SetNextLineStyle(col);
                ImPlot::PlotStairs(s.label.c_str(), s.xs.data(), s.ys.data(), n);
            } else {
                ImPlot::SetNextLineStyle(col);
                ImPlot::PlotLine(s.label.c_str(), s.xs.data(), s.ys.data(), n);
            }
        }
        ImPlot::EndPlot();
    }

    void draw(Scene& scene, const Context& ctx) override
    {
        (void)scene;
        (void)ctx;
    }

  protected:
    void subscribe(const rclcpp::Node::SharedPtr& node) override
    {
        graph_node_ = node;
        connected_ = false;
    }

    void clear() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        sources_.clear();
        connected_ = false;
        for (auto& s : series_) {
            s.clear();
        }
    }

    void restart() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& s : series_) {
            s.clear();
        }
        Timeline& tl = timeline();
        std::lock_guard<std::mutex> tlock(tl.mutex);
        tl.origin = std::numeric_limits<double>::quiet_NaN();
        tl.latest = 0.0;
    }

    void settings() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& s : series_) {
            const ImVec4 col(s.color.r, s.color.g, s.color.b, 1.0f);
            ImGui::TextColored(col, "%s", s.label.c_str());
            ImGui::SameLine();
            if (s.constant) {
                ImGui::TextDisabled("constant %g", *s.constant);
            } else if (!s.error.empty()) {
                ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.3f, 1.0f), "%s", s.error.c_str());
            } else {
                ImGui::TextDisabled("%s %s: %zu samples", s.topic.c_str(), s.field.c_str(), s.x.size());
            }
        }
    }

  private:
    struct Series
    {
        std::string label, topic, type, field, sigma, std, transform, when, style;
        double sigmas = 1.0, scale = 1.0, offset = 0.0, min_dt = 0.005;
        std::optional<double> constant;
        Rgba color;
        std::vector<MessageReader::Path> paths; // field; yaw: x, y, z, w
        std::optional<MessageReader::Path> sigma_path, std_path, when_path;
        bool when_zero = false;
        std::string error;
        double last_x = -std::numeric_limits<double>::infinity();
        std::deque<double> x, y, lo, hi;
        std::vector<double> xs, ys, los, his; // render thread

        void clear()
        {
            x.clear(), y.clear(), lo.clear(), hi.clear();
            last_x = -std::numeric_limits<double>::infinity();
        }
    };
    // One subscription per topic, for every series on it.
    struct Source
    {
        std::unique_ptr<MessageReader> reader;
        std::optional<MessageReader::Path> sec, nanosec;
        std::vector<std::size_t> series;
        rclcpp::GenericSubscription::SharedPtr sub;
    };

    // Subscribes to the topics whose type is known (from the config or the graph), once a second.
    void connect(const Context& ctx)
    {
        if (connected_ || !graph_node_ || std::chrono::steady_clock::now() - tried_ < std::chrono::seconds(1)) {
            return;
        }
        tried_ = std::chrono::steady_clock::now();
        const auto graph = graph_node_->get_topic_names_and_types();
        std::lock_guard<std::mutex> lock(mutex_);
        connected_ = true;
        for (std::size_t i = 0; i < series_.size(); ++i) {
            Series& s = series_[i];
            if (s.constant || (sources_.count(s.topic) && sources_[s.topic].sub)) {
                continue;
            }
            std::string type = s.type;
            if (type.empty()) {
                const auto it = graph.find(s.topic);
                if (it == graph.end() || it->second.empty()) {
                    s.error = "waiting for " + s.topic;
                    connected_ = false;
                    continue;
                }
                type = it->second.front();
            }
            try {
                subscribeTopic(s.topic, type);
            } catch (const std::exception& e) {
                s.error = e.what();
            }
        }
        (void)ctx;
    }

    // mutex_ held.
    void subscribeTopic(const std::string& topic, const std::string& type)
    {
        Source& src = sources_[topic];
        src.reader = std::make_unique<MessageReader>(type);
        if (src.reader->hasField("header")) {
            src.sec = src.reader->compile("header.stamp.sec");
            src.nanosec = src.reader->compile("header.stamp.nanosec");
        }
        for (std::size_t i = 0; i < series_.size(); ++i) {
            Series& s = series_[i];
            if (s.topic != topic) {
                continue;
            }
            try {
                s.paths.clear();
                if (s.transform == "yaw") {
                    for (const char* c : { ".x", ".y", ".z", ".w" }) {
                        s.paths.push_back(src.reader->compile(s.field + c));
                    }
                } else {
                    s.paths.push_back(src.reader->compile(s.field));
                }
                if (!s.sigma.empty()) {
                    s.sigma_path = src.reader->compile(s.sigma);
                }
                if (!s.std.empty()) {
                    s.std_path = src.reader->compile(s.std);
                }
                if (!s.when.empty()) {
                    s.when_zero = s.when.front() == '!';
                    s.when_path = src.reader->compile(s.when_zero ? s.when.substr(1) : s.when);
                }
                s.error.clear();
                src.series.push_back(i);
            } catch (const std::exception& e) {
                s.error = e.what();
            }
        }
        src.sub = graph_node_->create_generic_subscription(
          topic, type, qos(rclcpp::SensorDataQoS().keep_last(50)), [this, topic](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
              received();
              onMessage(topic, *msg);
          });
    }

    void onMessage(const std::string& topic, const rclcpp::SerializedMessage& msg)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        Source& src = sources_[topic];
        if (!src.reader || !src.reader->read(msg)) {
            return;
        }
        double stamp = graph_node_->now().seconds();
        if (src.sec && src.nanosec) {
            const auto sec = src.reader->value(*src.sec), ns = src.reader->value(*src.nanosec);
            if (sec && ns && (*sec != 0.0 || *ns != 0.0)) {
                stamp = *sec + *ns * 1e-9;
            }
        }
        if (wentBack(rclcpp::Time(static_cast<std::int64_t>(stamp * 1e9)))) {
            return;
        }
        const double x = relative(stamp);
        for (const std::size_t i : src.series) {
            Series& s = series_[i];
            if (x - s.last_x < s.min_dt && x >= s.last_x) {
                continue;
            }
            if (s.when_path) {
                const auto w = src.reader->value(*s.when_path);
                if (!w || ((*w != 0.0) == s.when_zero)) {
                    continue;
                }
            }
            const auto y = sample(src, s);
            if (!y) {
                continue;
            }
            s.last_x = x;
            s.x.push_back(x);
            s.y.push_back(*y);
            if (s.sigma_path || s.std_path) {
                const auto u = src.reader->value(s.sigma_path ? *s.sigma_path : *s.std_path);
                const double sd = !u || *u <= 0.0 ? 0.0 : s.sigma_path ? std::sqrt(*u) : *u;
                const double d = s.sigmas * sd * std::abs(s.scale);
                s.lo.push_back(*y - d);
                s.hi.push_back(*y + d);
            }
            while (!s.x.empty() && s.x.front() < x - history_) {
                s.x.pop_front(), s.y.pop_front();
                if (!s.lo.empty()) {
                    s.lo.pop_front(), s.hi.pop_front();
                }
            }
        }
    }

    std::optional<double> sample(const Source& src, const Series& s) const
    {
        double v;
        if (s.transform == "yaw") {
            double q[4];
            for (int k = 0; k < 4; ++k) {
                const auto c = src.reader->value(s.paths[k]);
                if (!c) {
                    return std::nullopt;
                }
                q[k] = *c;
            }
            v = std::atan2(2.0 * (q[3] * q[2] + q[0] * q[1]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]));
        } else {
            const auto c = src.reader->value(s.paths.front());
            if (!c) {
                return std::nullopt;
            }
            v = *c;
            if (s.transform == "sqrt") {
                v = v > 0.0 ? std::sqrt(v) : 0.0;
            }
        }
        if (s.transform == "deg") {
            v *= 180.0 / M_PI;
        }
        return v * s.scale + s.offset;
    }

    float height_;
    double history_;
    std::string y_label_;
    std::vector<Series> series_;
    std::map<std::string, Source> sources_;
    rclcpp::Node::SharedPtr graph_node_;
    bool connected_ = false;
    std::chrono::steady_clock::time_point tried_{};
};

} // namespace

std::unique_ptr<Display> makePlot(const YAML::Node& cfg)
{
    return std::make_unique<PlotDisplay>(cfg);
}

void plotControls()
{
    Timeline& t = timeline();
    std::lock_guard<std::mutex> lock(t.mutex);
    ImGui::Checkbox("pause (space)", &t.paused);
    if (!ImGui::GetIO().WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_Space)) {
        t.paused = !t.paused;
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(160.0f);
    ImGui::SliderFloat("window (s)", &t.window, 2.0f, 300.0f, "%.0f", ImGuiSliderFlags_Logarithmic);
    ImGui::SameLine();
    ImGui::TextDisabled("t = %.1f s", t.latest);
    if (t.paused) {
        ImGui::TextDisabled("paused: drag, or Ctrl + wheel to zoom; the data keeps coming");
    }
}

} // namespace toolkit_gui

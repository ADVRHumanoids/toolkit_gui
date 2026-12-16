// toolkit_gui: RViz-like layouts (YAML presets) and time-series plots in a Dear ImGui window.
//
//   ros2 run toolkit_gui toolkit_gui --ros-args -p preset:=<path>.yaml
//
// Parameters: preset (a path, or a name in this package's config/), fixed_frame, follow_frame, view_focal ([x, y, z]),
// view_distance, enable.<Display> (bool), topic.<Display> (string), screenshot (.ppm written
// after screenshot_after seconds, then exit), record_dir and record_fps (the record button: an
// .mp4 of the window, encoded by ffmpeg), record (start recording at once).
#include "add_display.hpp"
#include "config.hpp"
#include "displays/display.hpp"
#include "scene.hpp"
#include "recorder.hpp"
#include "tf_cache.hpp"

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <cstdio>
#include <fstream>
#include <map>
#include <mutex>
#include <thread>
#include <utility>

namespace {

using namespace toolkit_gui;

template <class T>
T param(const rclcpp::Node& node, const std::string& name, const T& fallback)
{
    return node.has_parameter(name) ? node.get_parameter(name).get_value<T>() : fallback;
}

void writePpm(const std::string& path, int width, int height)
{
    std::vector<unsigned char> rgb(static_cast<std::size_t>(width) * height * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << width << " " << height << "\n255\n";
    for (int row = height - 1; row >= 0; --row) {
        out.write(reinterpret_cast<const char*>(rgb.data() + static_cast<std::size_t>(row) * width * 3),
                  width * 3);
    }
}

// In [-pi, pi].
float wrapAngle(float a)
{
    return std::remainder(a, 2.0f * 3.14159265358979f);
}

bool frameCombo(const char* label, std::string& frame, const std::vector<std::string>& frames, bool none)
{
    bool changed = false;
    if (ImGui::BeginCombo(label, frame.empty() ? "(none)" : frame.c_str())) {
        if (none && ImGui::Selectable("(none)", frame.empty())) {
            frame.clear();
            changed = true;
        }
        for (const auto& f : frames) {
            if (ImGui::Selectable(f.c_str(), f == frame)) {
                frame = f;
                changed = true;
            }
        }
        ImGui::EndCombo();
    }
    return changed;
}

} // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
      "toolkit_gui", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    const auto log = node->get_logger();
    // use_sim_time not set: it follows the ROS graph, sim time while /clock has a publisher.
    const bool auto_clock =
      node->get_node_parameters_interface()->get_parameter_overrides().count("use_sim_time") == 0;

    const std::string preset_name = param<std::string>(*node, "preset", "default");
    Preset preset;
    try {
        preset = loadPreset(presetPath(preset_name));
    } catch (const std::exception& e) {
        RCLCPP_FATAL(log, "Preset '%s': %s", preset_name.c_str(), e.what());
        return 1;
    }
    preset.fixed_frame = param<std::string>(*node, "fixed_frame", preset.fixed_frame);
    preset.view_target = param<std::string>(*node, "follow_frame", preset.view_target);
    const auto focal = param<std::vector<double>>(*node, "view_focal", {});
    if (focal.size() == 3) {
        preset.camera.focal = Vec3(focal[0], focal[1], focal[2]);
    }
    preset.camera.distance = static_cast<float>(param<double>(*node, "view_distance", preset.camera.distance));
    preset.camera.yaw = wrapAngle(preset.camera.yaw);
    std::map<std::string, bool> enable;
    std::map<std::string, std::string> topic;
    node->get_parameters("enable", enable);
    node->get_parameters("topic", topic);
    for (auto& d : preset.displays) {
        const auto name = get<std::string>(d, "name", "");
        if (enable.count(name)) {
            d["enabled"] = enable[name];
        }
        if (topic.count(name)) {
            d["topic"] = topic[name];
        }
    }
    const auto screenshot = param<std::string>(*node, "screenshot", "");
    const double screenshot_after = param<double>(*node, "screenshot_after", 10.0);
    const char* home = std::getenv("HOME");
    const auto record_dir = param<std::string>(*node, "record_dir", home ? home : ".");
    const auto record_fps = static_cast<int>(param<std::int64_t>(*node, "record_fps", 30));
    bool record_now = param<bool>(*node, "record", false);

    // A log replayed again drops TF and display data: stamps going back over time_jump, then
    // advancing time_jump_confirm on the new timeline (late or stale network messages do not), or
    // the /clock going back over time_jump.
    const bool cleanup = param<bool>(*node, "time_jump_cleanup", true);
    const double time_jump = cleanup ? param<double>(*node, "time_jump", 5.0) : 0.0;
    const double time_jump_confirm = param<double>(*node, "time_jump_confirm", 1.0);
    Display::setJumpThreshold(time_jump, time_jump_confirm);
    TfCache tf(node, time_jump, time_jump_confirm);
    std::vector<std::unique_ptr<Display>> displays;
    try {
        for (const auto& d : preset.displays) {
            displays.push_back(makeDisplay(d));
        }
    } catch (const std::exception& e) {
        RCLCPP_FATAL(log, "Preset '%s': %s", preset_name.c_str(), e.what());
        return 1;
    }

    if (!glfwInit()) {
        RCLCPP_FATAL(log, "GLFW init failed (no display?)");
        return 1;
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_SAMPLES, 4);
    GLFWwindow* window = glfwCreateWindow(1600, 1000, ("toolkit_gui: " + preset_name).c_str(), nullptr, nullptr);
    if (!window) {
        RCLCPP_FATAL(log, "No OpenGL 3.3 window");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
        RCLCPP_FATAL(log, "GLEW init failed");
        return 1;
    }
    glGetError(); // GLEW on a core profile leaves GL_INVALID_ENUM
    glEnable(GL_MULTISAMPLE);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImPlot::GetInputMap().ZoomMod = ImGuiMod_Ctrl; // the wheel scrolls the Plots window, Ctrl + wheel zooms a plot
    ImGui::GetIO().IniFilename = nullptr;
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    {
        Scene scene;
        std::string error;
        if (!scene.init(error)) {
            RCLCPP_FATAL(log, "Shaders: %s", error.c_str());
            return 1;
        }
        for (auto& d : displays) {
            d->start(node);
        }
        // On /clock (use_sim_time), the clock going back is a replay restart for sure. tf2_ros's
        // Buffer clears itself then.
        // The jump callback (executor thread) reads displays; the render thread adds to it.
        std::mutex displays_mutex;
        std::vector<std::pair<std::chrono::steady_clock::time_point, std::unique_ptr<Display>>> removed;
        rclcpp::JumpHandler::SharedPtr clock_jump;
        if (time_jump > 0.0) {
            rcl_jump_threshold_t threshold{};
            threshold.on_clock_change = false;
            threshold.min_forward.nanoseconds = 0; // forward jumps ignored
            threshold.min_backward.nanoseconds = -static_cast<std::int64_t>(time_jump * 1e9);
            clock_jump = node->get_clock()->create_jump_callback(
              nullptr,
              [&displays, &displays_mutex, &tf, log](const rcl_time_jump_t&) {
                  RCLCPP_INFO(log, "/clock went back: dropping older data");
                  tf.resetJump();
                  std::lock_guard<std::mutex> lock(displays_mutex);
                  for (auto& d : displays) {
                      d->requestRestart();
                  }
              },
              threshold);
        }
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
        executor.add_node(node);
        std::thread spinner([&executor] { executor.spin(); });

        Context ctx{ node, &tf, preset.fixed_frame, std::nullopt };
        Camera camera = preset.camera;
        std::string follow = preset.view_target;
        bool follow_yaw = preset.view_type == "follow";
        Rgba background = preset.background;
        const auto started = std::chrono::steady_clock::now();
        std::vector<std::string> frames;
        bool click_in_view = false;
        float panel_width = 420.0f; // display pixels, of the previous frame
        bool show_panel = true;     // H toggles
        const bool has_plots = std::any_of(displays.begin(), displays.end(), [](const auto& d) { return d->hasOverlay(); });
        float plots_width = 560.0f; // display pixels, of the previous frame
        bool show_plots = has_plots; // P toggles
        // Fullscreen (F11 or the button; Esc leaves): the 3D view only, on the window's monitor.
        bool fullscreen = false;
        int windowed[4] = { 0, 0, 0, 0 }; // x, y, width, height to restore
        auto fullscreen_at = started;
        const auto setFullscreen = [&](bool on) {
            if (on == fullscreen) {
                return;
            }
            fullscreen = on;
            if (!on) {
                glfwSetWindowMonitor(window, nullptr, windowed[0], windowed[1], windowed[2], windowed[3], GLFW_DONT_CARE);
                return;
            }
            glfwGetWindowPos(window, &windowed[0], &windowed[1]);
            glfwGetWindowSize(window, &windowed[2], &windowed[3]);
            GLFWmonitor* monitor = glfwGetPrimaryMonitor();
            int count = 0;
            GLFWmonitor** monitors = glfwGetMonitors(&count);
            const int cx = windowed[0] + windowed[2] / 2, cy = windowed[1] + windowed[3] / 2;
            for (int k = 0; k < count; ++k) {
                int mx = 0, my = 0;
                glfwGetMonitorPos(monitors[k], &mx, &my);
                const GLFWvidmode* mode = glfwGetVideoMode(monitors[k]);
                if (cx >= mx && cx < mx + mode->width && cy >= my && cy < my + mode->height) {
                    monitor = monitors[k];
                }
            }
            const GLFWvidmode* mode = glfwGetVideoMode(monitor);
            glfwSetWindowMonitor(window, monitor, 0, 0, mode->width, mode->height, mode->refreshRate);
            fullscreen_at = std::chrono::steady_clock::now();
        };
        auto frames_at = started - std::chrono::seconds(10);
        Tiling tiling; // panes tiled around the 3D view
        Recorder recorder;
        const bool can_record = Recorder::available();

        while (!glfwWindowShouldClose(window) && rclcpp::ok()) {
            glfwPollEvents();
            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();
            ImGuiIO& io = ImGui::GetIO();

            // RViz mouse: left orbits, middle (or shift + left) pans, right and wheel zoom.
            float yaw_offset = 0.0f;
            Vec3 target = Vec3::Zero();
            if (!follow.empty()) {
                if (const auto t = tf.lookup(ctx.fixed_frame, follow, rclcpp::Time(), true)) {
                    target = t->translation();
                    if (follow_yaw) {
                        const Vec3 x = t->rotation().col(0);
                        yaw_offset = std::atan2(x.y(), x.x());
                    }
                }
            }
            // A click picks (displays with pick); a drag moves the view, unless a tool has the button.
            const bool tool = std::any_of(displays.begin(), displays.end(),
                                          [](const auto& d) { return d->enabled() && d->capturesMouse(); });
            ctx.click.reset();
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                click_in_view = !io.WantCaptureMouse;
            }
            if (ImGui::IsMouseReleased(ImGuiMouseButton_Left) && click_in_view && !io.KeyShift && !tool &&
                ImGui::GetMouseDragDelta(ImGuiMouseButton_Left).x == 0.0f &&
                ImGui::GetMouseDragDelta(ImGuiMouseButton_Left).y == 0.0f) {
                ctx.click = Eigen::Vector2f(io.MousePos.x, io.MousePos.y);
            }
            if (!io.WantCaptureMouse) {
                const ImVec2 d = io.MouseDelta;
                const bool pan = ImGui::IsMouseDown(ImGuiMouseButton_Middle) ||
                                 (ImGui::IsMouseDown(ImGuiMouseButton_Left) && io.KeyShift);
                if (pan) {
                    const float s = camera.distance * 2.0f * std::tan(camera.fov_y / 2.0f) /
                                    std::max(tiling.view().y1 - tiling.view().y0, 1.0f);
                    const Mat4 v = camera.view(yaw_offset);
                    const Vec3 right = v.block<1, 3>(0, 0).transpose(), up = v.block<1, 3>(1, 0).transpose();
                    camera.focal += (-d.x * right + d.y * up) * s;
                } else if (ImGui::IsMouseDown(ImGuiMouseButton_Left) && !tool) {
                    camera.yaw = wrapAngle(camera.yaw - d.x * 0.005f);
                    camera.pitch = std::clamp(camera.pitch + d.y * 0.005f, -1.57f, 1.57f);
                } else if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
                    camera.distance *= std::exp(d.y * 0.01f);
                }
                camera.distance = std::clamp(camera.distance * std::pow(0.9f, io.MouseWheel), 0.05f, 5000.0f);
            }
            if (!io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_F)) {
                camera = preset.camera;
            }
            if (!io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_H)) {
                show_panel = !show_panel;
            }
            if (has_plots && !io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_P)) {
                show_plots = !show_plots;
            }
            if (!io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_F11)) {
                setFullscreen(!fullscreen);
            }
            // An armed tool takes Esc first (SetGoal cancels).
            if (fullscreen && !tool && !io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_Escape)) {
                setFullscreen(false);
            }

            Camera view = camera;
            view.focal += target;
            int width = 0, height = 0;
            glfwGetFramebufferSize(window, &width, &height);
            // The panes are tiled between the panel and the plots.
            const float panel = show_panel && !fullscreen ? panel_width : 0.0f;
            const float plots = show_plots && !fullscreen ? plots_width : 0.0f;
            // Tiled panes take their sides of the rest; the 3D view is what they leave.
            tiling.begin({ panel, 0.0f, io.DisplaySize.x - plots, io.DisplaySize.y });
            ctx.tiling = &tiling;
            for (const Side side : { Side::Left, Side::Right, Side::Top, Side::Bottom }) {
                // Grey where the panes leave the columns and bands unused.
                const Tiling::Rect& a = tiling.area(side);
                ImGui::GetBackgroundDrawList()->AddRectFilled(ImVec2(a.x0, a.y0), ImVec2(a.x1, a.y1),
                                                              IM_COL32(70, 70, 74, 255));
            }
            const Tiling::Rect& v = tiling.view();
            const ImVec2 fb = io.DisplayFramebufferScale;
            const int view_x = std::clamp(static_cast<int>(v.x0 * fb.x), 0, width - 1);
            const int view_y = std::clamp(static_cast<int>(v.y0 * fb.y), 0, height - 1);
            scene.begin(view_x, view_y, std::max(1, static_cast<int>(v.x1 * fb.x) - view_x),
                        std::max(1, static_cast<int>(v.y1 * fb.y) - view_y), height, view, yaw_offset, background);
            for (auto& d : displays) {
                if (d->enabled()) {
                    d->render(scene, ctx);
                }
            }
            scene.flushLabels(ImGui::GetBackgroundDrawList());

            if (std::chrono::steady_clock::now() - frames_at > std::chrono::seconds(1)) {
                if (auto_clock) {
                    const bool sim = node->count_publishers("/clock") > 0;
                    if (sim != node->get_parameter("use_sim_time").as_bool()) {
                        node->set_parameter(rclcpp::Parameter("use_sim_time", sim));
                        RCLCPP_INFO(log, "%s", sim ? "/clock is published: sim time" : "no /clock publisher: wall time");
                    }
                }
                frames = tf.frames();
                frames_at = std::chrono::steady_clock::now();
            }
            if (fullscreen && std::chrono::steady_clock::now() - fullscreen_at < std::chrono::seconds(3)) {
                const char* hint = "Esc leaves fullscreen";
                const ImVec2 size = ImGui::CalcTextSize(hint);
                ImGui::GetForegroundDrawList()->AddText(ImVec2((io.DisplaySize.x - size.x) / 2, 20),
                                                        IM_COL32(255, 255, 255, 220), hint);
            }
            if (show_panel && !fullscreen) {
                // Anchored to the left edge at full height; only the width can be dragged.
                ImGui::SetNextWindowPos(ImVec2(0, 0), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(420, io.DisplaySize.y), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowSizeConstraints(ImVec2(200, io.DisplaySize.y),
                                                    ImVec2(std::max(200.0f, io.DisplaySize.x * 0.8f), io.DisplaySize.y));
                ImGui::Begin("Displays", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
                panel_width = ImGui::GetWindowWidth();
                // Everything but the add button scrolls: the button stays at the bottom.
                ImGui::BeginChild("scroll", ImVec2(0, -(addDisplayButtonHeight() + ImGui::GetStyle().ItemSpacing.y)));
                if (ImGui::CollapsingHeader("Global", ImGuiTreeNodeFlags_DefaultOpen)) {
                    std::string fixed = ctx.fixed_frame;
                    if (frameCombo("fixed frame", fixed, frames, false)) {
                        ctx.fixed_frame = fixed;
                    }
                    frameCombo("follow", follow, frames, true);
                    ImGui::SameLine();
                    ImGui::Checkbox("yaw", &follow_yaw);
                    colorEdit("background", background);
                    ImGui::TextDisabled(has_plots ? "H hides this panel, P the plots (Ctrl + wheel zooms one)"
                                                  : "H hides this panel");
                    if (ImGui::Button("fullscreen (F11)")) {
                        setFullscreen(true);
                    }
                    ImGui::SameLine();
                    ImGui::TextDisabled("the view only; Esc leaves");
                    if (ImGui::Button("reset view (F)")) {
                        camera = preset.camera;
                        follow = preset.view_target;
                    }
                    ImGui::SameLine();
                    ImGui::TextDisabled("distance %.1f m, yaw %.2f, pitch %.2f", camera.distance, camera.yaw,
                                        camera.pitch);
                    ImGui::TextDisabled("%.0f fps, %s time%s %.1f", io.Framerate,
                                        node->get_parameter("use_sim_time").as_bool() ? "sim" : "wall",
                                        auto_clock ? " (auto)" : "", node->now().seconds());
                    if (!can_record) {
                        ImGui::TextDisabled("record: ffmpeg not found");
                    } else if (!recorder.active()) {
                        if (ImGui::Button("record") || std::exchange(record_now, false)) {
                            char stamp[32];
                            const std::time_t now = std::time(nullptr);
                            std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
                            const auto path = record_dir + "/toolkit_gui_" + stamp + ".mp4";
                            if (recorder.start(path, width, height, record_fps)) {
                                RCLCPP_INFO(log, "Recording %s", path.c_str());
                            }
                        }
                        if (!recorder.path().empty()) {
                            ImGui::SameLine();
                            ImGui::TextDisabled("%s", recorder.error().empty() ? recorder.path().c_str()
                                                                               : recorder.error().c_str());
                        }
                    } else {
                        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.7f, 0.1f, 0.1f, 1.0f));
                        const bool stop = ImGui::Button("stop");
                        ImGui::PopStyleColor();
                        ImGui::SameLine();
                        const int t = static_cast<int>(recorder.seconds());
                        ImGui::Text("REC %02d:%02d%s", t / 60, t % 60,
                                    recorder.dropped() ? " (frames dropped: ffmpeg behind)" : "");
                        if (stop) {
                            recorder.stop();
                            RCLCPP_INFO(log, "Wrote %s", recorder.path().c_str());
                        }
                    }
                }
                ImGui::Separator();
                std::size_t remove = displays.size();
                for (std::size_t k = 0; k < displays.size(); ++k) {
                    if (displays[k]->panel(ctx)) {
                        remove = k;
                    }
                }
                ImGui::EndChild();
                if (remove < displays.size()) {
                    // Callbacks already running still use it: destroyed a second later.
                    displays[remove]->stop();
                    RCLCPP_INFO(log, "Removed display %s", displays[remove]->name().c_str());
                    std::lock_guard<std::mutex> lock(displays_mutex);
                    removed.emplace_back(std::chrono::steady_clock::now(), std::move(displays[remove]));
                    displays.erase(displays.begin() + static_cast<std::ptrdiff_t>(remove));
                }
                removed.erase(std::remove_if(removed.begin(), removed.end(),
                                             [](const auto& r) {
                                                 return std::chrono::steady_clock::now() - r.first > std::chrono::seconds(1);
                                             }),
                              removed.end());
                std::vector<std::string> names;
                for (const auto& d : displays) {
                    names.push_back(d->name());
                }
                if (const auto cfg = addDisplayButton(*node, names)) {
                    auto d = makeDisplay(*cfg);
                    d->start(node);
                    RCLCPP_INFO(log, "Added display %s", d->name().c_str());
                    std::lock_guard<std::mutex> lock(displays_mutex);
                    displays.push_back(std::move(d));
                }
                ImGui::End();
            }

            if (show_plots && !fullscreen) {
                // Anchored to the right edge at full height; only the width can be dragged.
                ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x, 0), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
                ImGui::SetNextWindowSize(ImVec2(560, io.DisplaySize.y), ImGuiCond_FirstUseEver);
                ImGui::SetNextWindowSizeConstraints(ImVec2(240, io.DisplaySize.y),
                                                    ImVec2(std::max(240.0f, io.DisplaySize.x * 0.8f), io.DisplaySize.y));
                ImGui::Begin("Plots", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
                plots_width = ImGui::GetWindowWidth();
                plotControls();
                for (auto& d : displays) {
                    if (d->enabled() && d->hasOverlay()) {
                        d->overlay(ctx);
                    }
                }
                ImGui::End();
            }

            ImGui::Render();
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            recorder.capture(width, height);
            if (!screenshot.empty() &&
                std::chrono::steady_clock::now() - started > std::chrono::duration<double>(screenshot_after)) {
                writePpm(screenshot, width, height);
                RCLCPP_INFO(log, "Wrote %s", screenshot.c_str());
                glfwSetWindowShouldClose(window, GLFW_TRUE);
            }
            glfwSwapBuffers(window);
        }

        executor.cancel();
        spinner.join();
        displays.clear(); // GL buffers, with the context current
        removed.clear();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    rclcpp::shutdown();
    return 0;
}

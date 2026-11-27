#include "recorder.hpp"

#include <GL/glew.h>

#include <csignal>
#include <cstdlib>

namespace toolkit_gui {

namespace {

constexpr std::size_t kMaxQueued = 60;

std::string shellQuote(const std::string& s)
{
    std::string out = "'";
    for (char c : s) {
        out += c == '\'' ? std::string("'\\''") : std::string(1, c);
    }
    return out + "'";
}

} // namespace

bool Recorder::available()
{
    return std::system("command -v ffmpeg >/dev/null 2>&1") == 0;
}

bool Recorder::start(const std::string& path, int width, int height, int fps)
{
    stop();
    error_.clear();
    // A dead ffmpeg MUST NOT kill the viewer: writes then fail instead.
    std::signal(SIGPIPE, SIG_IGN);
    const std::string cmd = "ffmpeg -loglevel error -y -f rawvideo -pix_fmt rgb24 -s " +
                            std::to_string(width) + "x" + std::to_string(height) + " -r " +
                            std::to_string(fps) +
                            " -i - -vf 'vflip,scale=trunc(iw/2)*2:trunc(ih/2)*2' -c:v libx264 "
                            "-preset veryfast -crf 20 -pix_fmt yuv420p " +
                            shellQuote(path);
    pipe_ = popen(cmd.c_str(), "w");
    if (!pipe_) {
        error_ = "cannot start ffmpeg";
        return false;
    }
    path_ = path;
    width_ = width, height_ = height, fps_ = fps;
    frames_ = 0;
    dropped_ = 0;
    stopping_ = false;
    failed_ = false;
    started_ = std::chrono::steady_clock::now();
    writer_ = std::thread([this] { write(); });
    return true;
}

void Recorder::stop()
{
    if (!pipe_) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    cv_.notify_all();
    writer_.join();
    if ((pclose(pipe_) != 0 || failed_) && error_.empty()) {
        error_ = "ffmpeg failed: " + path_ + " may be incomplete";
    }
    pipe_ = nullptr;
}

void Recorder::capture(int width, int height)
{
    if (!pipe_) {
        return;
    }
    if (failed_) {
        stop();
        return;
    }
    if (width != width_ || height != height_) {
        stop();
        error_ = "window resized: recording stopped";
        return;
    }
    const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
    const auto due = static_cast<std::int64_t>(elapsed * fps_) + 1 - frames_;
    if (due <= 0) {
        return;
    }
    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(width) * height * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, 0, width, height, GL_RGB, GL_UNSIGNED_BYTE, rgb.data());
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (std::int64_t k = 0; k < due; ++k) {
            if (queue_.size() >= kMaxQueued) {
                ++dropped_; // ffmpeg is behind
                continue;
            }
            queue_.push_back(k + 1 < due ? rgb : std::move(rgb));
        }
    }
    frames_ += due;
    cv_.notify_all();
}

double Recorder::seconds() const
{
    return pipe_ ? static_cast<double>(frames_) / fps_ : 0.0;
}

void Recorder::write()
{
    for (;;) {
        std::vector<std::uint8_t> frame;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
            if (queue_.empty()) {
                return; // stopping, all written
            }
            frame = std::move(queue_.front());
            queue_.pop_front();
        }
        if (std::fwrite(frame.data(), 1, frame.size(), pipe_) != frame.size()) {
            failed_ = true;
            return;
        }
    }
}

} // namespace toolkit_gui

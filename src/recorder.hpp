#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace toolkit_gui {

// The window as an H.264 video: frames read back from OpenGL, encoded by an ffmpeg process.
class Recorder
{
  public:
    ~Recorder() { stop(); }

    static bool available(); // ffmpeg on PATH
    bool start(const std::string& path, int width, int height, int fps);
    // Waits for ffmpeg to encode what is queued.
    void stop();
    bool active() const { return pipe_ != nullptr; }
    // Render thread, after drawing, before the buffer swap: queues the frames due since the start
    // (repeats the frame when rendering is slower than fps, so the video keeps wall time).
    void capture(int width, int height);

    double seconds() const;
    std::size_t dropped() const { return dropped_; }
    const std::string& path() const { return path_; }
    const std::string& error() const { return error_; }

  private:
    void write();

    std::FILE* pipe_ = nullptr;
    std::thread writer_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::vector<std::uint8_t>> queue_;
    bool stopping_ = false;
    std::atomic<bool> failed_{ false }; // set by the writer thread
    int width_ = 0, height_ = 0, fps_ = 30;
    std::chrono::steady_clock::time_point started_;
    std::int64_t frames_ = 0;
    std::size_t dropped_ = 0;
    std::string path_, error_;
};

} // namespace toolkit_gui

#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>

namespace toolkit_gui {

// Tells a log replayed again from stamps arriving late, in bursts or repeated (network bridges).
// A stamp over `threshold` behind the newest opens a candidate timeline. It is confirmed when, for
// `confirm` of wall time and at least kConfirmMessages messages, stamps keep arriving on it and
// advancing, with none on the old timeline (which cancels it). A replay's new timeline does that;
// late or stale messages do not while the live source keeps sending, and a delayed burst arrives
// in much less than `confirm`.
class TimeJumpDetector
{
  public:
    static constexpr int kConfirmMessages = 5;

    TimeJumpDetector(std::int64_t threshold_ns, std::int64_t confirm_ns)
      : threshold_(threshold_ns)
      , confirm_(confirm_ns)
    {
    }

    // Whether this stamp confirms a jump back. Zero stamps are ignored. Thread-safe.
    bool update(std::int64_t ns)
    {
        if (ns == 0 || threshold_ <= 0) {
            return false;
        }
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(mutex_);
        if (ns >= newest_ - threshold_) {
            newest_ = ns > newest_ ? ns : newest_;
            candidate_ = false; // the old timeline is alive
            return false;
        }
        if (!candidate_ || ns < start_ - threshold_) {
            candidate_ = true;
            start_ = cand_newest_ = ns;
            opened_ = now;
            count_ = 1;
            return false;
        }
        cand_newest_ = ns > cand_newest_ ? ns : cand_newest_;
        ++count_;
        // Stamps advance at least a quarter of wall time (a bag played at rate 0.25).
        if (count_ < kConfirmMessages || now - opened_ < std::chrono::nanoseconds(confirm_) ||
            cand_newest_ - start_ < confirm_ / 4) {
            return false;
        }
        newest_ = cand_newest_;
        candidate_ = false;
        return true;
    }

    // Takes the next stamp as the newest (after a restart detected otherwise).
    void reset()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        newest_ = 0;
        candidate_ = false;
    }

  private:
    std::mutex mutex_;
    std::int64_t threshold_, confirm_;
    std::int64_t newest_ = 0;
    bool candidate_ = false;
    std::int64_t start_ = 0, cand_newest_ = 0;
    std::chrono::steady_clock::time_point opened_;
    int count_ = 0;
};

} // namespace toolkit_gui

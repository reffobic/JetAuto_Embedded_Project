// Pure C++ (no ROS) filtering + hysteresis logic for the low-obstacle guard.
// Kept header-only and ROS-free so it can be unit-tested anywhere.
#ifndef JETAUTO_ULTRASONIC_RANGE_FILTER_H
#define JETAUTO_ULTRASONIC_RANGE_FILTER_H

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

namespace jetauto_ultrasonic
{

// Sliding-window median filter. Ultrasonic sensors produce occasional
// spikes (missed echo -> max range, multipath -> random short reading);
// a median of ~5 samples removes single-sample outliers without much lag.
class MedianFilter
{
public:
  explicit MedianFilter(size_t window = 5) : window_(window < 1 ? 1 : window) {}

  // Add a sample; non-finite samples are ignored. Returns the current median
  // (NaN if no valid samples yet).
  double add(double v)
  {
    if (std::isfinite(v))
    {
      buf_.push_back(v);
      while (buf_.size() > window_)
        buf_.pop_front();
    }
    return value();
  }

  double value() const
  {
    if (buf_.empty())
      return std::nan("");
    std::vector<double> s(buf_.begin(), buf_.end());
    std::sort(s.begin(), s.end());
    const size_t n = s.size();
    return (n % 2) ? s[n / 2] : 0.5 * (s[n / 2 - 1] + s[n / 2]);
  }

  void reset() { buf_.clear(); }
  size_t size() const { return buf_.size(); }

private:
  size_t window_;
  std::deque<double> buf_;
};

// Two-threshold (Schmitt trigger) obstacle detector.
//   - becomes BLOCKED once distance < stop_dist for `confirm` consecutive samples
//   - becomes CLEAR  once distance > clear_dist for `confirm` consecutive samples
// The gap between stop_dist and clear_dist prevents chattering at the boundary.
class Hysteresis
{
public:
  Hysteresis(double stop_dist, double clear_dist, int confirm)
    : stop_(stop_dist), clear_(std::max(clear_dist, stop_dist)), confirm_(confirm < 1 ? 1 : confirm)
  {
  }

  bool update(double dist)
  {
    if (!std::isfinite(dist))
      return blocked_;
    if (!blocked_)
    {
      streak_ = (dist < stop_) ? streak_ + 1 : 0;
      if (streak_ >= confirm_)
      {
        blocked_ = true;
        streak_ = 0;
      }
    }
    else
    {
      streak_ = (dist > clear_) ? streak_ + 1 : 0;
      if (streak_ >= confirm_)
      {
        blocked_ = false;
        streak_ = 0;
      }
    }
    return blocked_;
  }

  bool blocked() const { return blocked_; }
  void reset()
  {
    blocked_ = false;
    streak_ = 0;
  }

private:
  double stop_, clear_;
  int confirm_;
  int streak_ = 0;
  bool blocked_ = false;
};

}  // namespace jetauto_ultrasonic

#endif  // JETAUTO_ULTRASONIC_RANGE_FILTER_H

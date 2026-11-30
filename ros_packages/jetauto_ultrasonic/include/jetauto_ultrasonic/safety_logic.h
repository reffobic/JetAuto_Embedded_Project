// Pure C++ (no ROS) logic for the cmd_vel safety gate and the virtual-obstacle map.
// Header-only so it is unit-tested without a robot.
#ifndef JETAUTO_ULTRASONIC_SAFETY_LOGIC_H
#define JETAUTO_ULTRASONIC_SAFETY_LOGIC_H

#include <cmath>
#include <cstdint>
#include <vector>

namespace jetauto_ultrasonic
{

// ------------------------------------------------------------------ safety gate
struct Cmd
{
  double vx = 0.0, vy = 0.0, wz = 0.0;
};

enum class GateLevel
{
  CLEAR,            // pass everything
  FORWARD_BLOCKED,  // something low/close in front: no vx > 0, everything else allowed
  STOPPED           // full stop (e.g. human ahead, task #1)
};

inline const char* toString(GateLevel l)
{
  switch (l)
  {
    case GateLevel::FORWARD_BLOCKED:
      return "FORWARD_BLOCKED";
    case GateLevel::STOPPED:
      return "STOPPED";
    default:
      return "CLEAR";
  }
}

// Returns the command that is allowed through. `changed` tells whether the gate intervened.
inline Cmd applyGate(const Cmd& in, GateLevel level, bool& changed, double eps = 1e-3)
{
  Cmd out = in;
  if (level == GateLevel::STOPPED)
    out = Cmd();
  else if (level == GateLevel::FORWARD_BLOCKED && in.vx > eps)
    out.vx = 0.0;
  changed = std::fabs(out.vx - in.vx) > 1e-9 || std::fabs(out.vy - in.vy) > 1e-9 || std::fabs(out.wz - in.wz) > 1e-9;
  return out;
}

// ------------------------------------------------------------------ virtual obstacles
// Obstacles the LiDAR can't see (low objects from ultrasonic, glass/mirrors from task #5)
// are stored in WORLD coordinates so they survive gmapping growing/shifting the map.
struct VirtualObstacle
{
  double x, y;   // map frame (m)
  double stamp;  // seconds, last time it was (re)observed
};

class VirtualObstacleStore
{
public:
  // merge_dist: a new point closer than this to an existing one just refreshes it.
  explicit VirtualObstacleStore(double merge_dist = 0.05, size_t max_points = 2000)
    : merge2_(merge_dist * merge_dist), max_points_(max_points)
  {
  }

  void add(double x, double y, double now)
  {
    for (auto& o : pts_)
      if ((o.x - x) * (o.x - x) + (o.y - y) * (o.y - y) < merge2_)
      {
        o.stamp = now;
        return;
      }
    if (pts_.size() >= max_points_)
      pts_.erase(pts_.begin());  // drop oldest-inserted
    pts_.push_back({ x, y, now });
  }

  // Remove points not re-observed for `lifetime` seconds (lifetime <= 0 keeps forever).
  void prune(double now, double lifetime)
  {
    if (lifetime <= 0)
      return;
    std::vector<VirtualObstacle> keep;
    for (const auto& o : pts_)
      if (now - o.stamp <= lifetime)
        keep.push_back(o);
    pts_.swap(keep);
  }

  void clear() { pts_.clear(); }
  const std::vector<VirtualObstacle>& points() const { return pts_; }

  // Paint every point as a filled disc of `radius` meters with value `occ` into a row-major
  // occupancy grid (ROS OccupancyGrid layout). Returns number of cells changed.
  size_t paint(std::vector<int8_t>& data, uint32_t width, uint32_t height, double resolution, double origin_x,
               double origin_y, double radius, int8_t occ = 100) const
  {
    size_t changed = 0;
    if (resolution <= 0 || data.size() < static_cast<size_t>(width) * height)
      return 0;
    const int r = static_cast<int>(std::ceil(radius / resolution));
    for (const auto& o : pts_)
    {
      const int cx = static_cast<int>(std::floor((o.x - origin_x) / resolution));
      const int cy = static_cast<int>(std::floor((o.y - origin_y) / resolution));
      for (int dy = -r; dy <= r; ++dy)
        for (int dx = -r; dx <= r; ++dx)
        {
          if ((dx * dx + dy * dy) * resolution * resolution > radius * radius + 1e-12)
            continue;
          const int gx = cx + dx, gy = cy + dy;
          if (gx < 0 || gy < 0 || gx >= static_cast<int>(width) || gy >= static_cast<int>(height))
            continue;
          int8_t& cell = data[static_cast<size_t>(gy) * width + gx];
          if (cell != occ)
          {
            cell = occ;
            ++changed;
          }
        }
    }
    return changed;
  }

private:
  double merge2_;
  size_t max_points_;
  std::vector<VirtualObstacle> pts_;
};

}  // namespace jetauto_ultrasonic

#endif  // JETAUTO_ULTRASONIC_SAFETY_LOGIC_H

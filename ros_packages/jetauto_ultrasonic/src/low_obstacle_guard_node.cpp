// low_obstacle_guard_node
// Turns the raw ultrasonic range into a debounced "something low is right in front of us" flag.
//
// Subscribes:
//   /ultrasonic/range   sensor_msgs/Range   (from ultrasonic_driver_node)
//   /scan               sensor_msgs/LaserScan (only to report whether the LiDAR also sees it)
// Publishes (20 Hz):
//   /ultrasonic/low_obstacle      std_msgs/Bool     true => forward motion must be blocked
//   /ultrasonic/filtered_range    std_msgs/Float32  median-filtered distance (m), +inf if clear
//   /ultrasonic/lidar_missed      std_msgs/Bool     true => ultrasonic blocked but LiDAR front is clear
//                                                   (a genuinely low object, or glass -> see task #5)
//   /ultrasonic/sensor_ok         std_msgs/Bool     false => no fresh range data
//
// Consumers (web dashboard, other safety logic) should treat low_obstacle=true as "no vx > 0".

#include <cmath>
#include <limits>

#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/Range.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>

#include "jetauto_ultrasonic/range_filter.h"

using jetauto_ultrasonic::Hysteresis;
using jetauto_ultrasonic::MedianFilter;

class LowObstacleGuard
{
public:
  LowObstacleGuard(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : filter_(pnh.param("median_window", 5))
    , hyst_(pnh.param("stop_distance", 0.25), pnh.param("clear_distance", 0.35), pnh.param("confirm_samples", 2))
  {
    pnh.param("stale_timeout", stale_timeout_, 0.5);
    pnh.param("block_on_stale", block_on_stale_, false);
    pnh.param("lidar_front_angle", lidar_front_angle_, 0.0);
    pnh.param("lidar_half_width", lidar_half_width_, 0.20);  // rad, ~ +/-11 deg
    clear_distance_ = pnh.param("clear_distance", 0.35);

    sub_range_ = nh.subscribe("ultrasonic/range", 10, &LowObstacleGuard::onRange, this);
    sub_scan_ = nh.subscribe("scan", 1, &LowObstacleGuard::onScan, this);
    pub_block_ = nh.advertise<std_msgs::Bool>("ultrasonic/low_obstacle", 1);
    pub_filtered_ = nh.advertise<std_msgs::Float32>("ultrasonic/filtered_range", 1);
    pub_missed_ = nh.advertise<std_msgs::Bool>("ultrasonic/lidar_missed", 1);
    pub_ok_ = nh.advertise<std_msgs::Bool>("ultrasonic/sensor_ok", 1);
    timer_ = nh.createTimer(ros::Duration(0.05), &LowObstacleGuard::onTimer, this);
  }

private:
  void onRange(const sensor_msgs::Range::ConstPtr& msg)
  {
    double r = msg->range;
    if (std::isinf(r) && r < 0)
      r = 0.0;  // closer than min_range => definitely blocked
    else if (std::isinf(r))
      r = 1e3;  // nothing within range => far
    const double med = filter_.add(r);
    const bool was = hyst_.blocked();
    const bool now = hyst_.update(med);
    if (now != was)
      ROS_INFO("low_obstacle_guard: %s (%.2f m)", now ? "BLOCKED" : "clear", med);
    last_range_time_ = ros::Time::now();
  }

  void onScan(const sensor_msgs::LaserScan::ConstPtr& msg)
  {
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
      const double a = msg->angle_min + i * msg->angle_increment;
      const double d = std::atan2(std::sin(a - lidar_front_angle_), std::cos(a - lidar_front_angle_));
      const double r = msg->ranges[i];
      if (std::fabs(d) <= lidar_half_width_ && std::isfinite(r) && r >= msg->range_min && r < best)
        best = r;
    }
    lidar_front_ = best;
    last_scan_time_ = ros::Time::now();
  }

  void onTimer(const ros::TimerEvent&)
  {
    const ros::Time now = ros::Time::now();
    const bool fresh = !last_range_time_.isZero() && (now - last_range_time_).toSec() < stale_timeout_;
    if (!fresh && filter_.size() > 0)
    {
      // Drop history so a stale "blocked" can't stick forever after the sensor dies.
      filter_.reset();
      hyst_.reset();
    }

    const bool blocked = fresh ? hyst_.blocked() : block_on_stale_;
    const double med = filter_.value();

    std_msgs::Bool b;
    b.data = blocked;
    pub_block_.publish(b);

    std_msgs::Float32 f;
    f.data = (fresh && std::isfinite(med) && med < 100.0) ? static_cast<float>(med)
                                                          : std::numeric_limits<float>::infinity();
    pub_filtered_.publish(f);

    const bool scan_fresh = !last_scan_time_.isZero() && (now - last_scan_time_).toSec() < 0.5;
    std_msgs::Bool m;
    m.data = fresh && blocked && scan_fresh && lidar_front_ > clear_distance_;
    pub_missed_.publish(m);

    std_msgs::Bool ok;
    ok.data = fresh;
    pub_ok_.publish(ok);
    if (!fresh)
      ROS_WARN_THROTTLE(10.0, "low_obstacle_guard: no fresh /ultrasonic/range data");
  }

  MedianFilter filter_;
  Hysteresis hyst_;
  double stale_timeout_, lidar_front_angle_, lidar_half_width_, clear_distance_;
  bool block_on_stale_;
  double lidar_front_ = std::numeric_limits<double>::infinity();
  ros::Time last_range_time_, last_scan_time_;
  ros::Subscriber sub_range_, sub_scan_;
  ros::Publisher pub_block_, pub_filtered_, pub_missed_, pub_ok_;
  ros::Timer timer_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "low_obstacle_guard");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  LowObstacleGuard guard(nh, pnh);
  ros::spin();
  return 0;
}

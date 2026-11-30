// obstacle_marker_node
// Remembers obstacles the LiDAR cannot see and paints them onto a copy of the SLAM map,
// so the frontier explorer / navigation stop choosing paths straight through them.
//
// Subscribes:
//   /map                         nav_msgs/OccupancyGrid  (gmapping)
//   /ultrasonic/low_obstacle     std_msgs/Bool
//   /ultrasonic/filtered_range   std_msgs/Float32        distance to the obstacle (m)
//   /virtual_obstacles/add       geometry_msgs/PointStamped  any frame -> e.g. task #5 glass/mirror hits
// Publishes:
//   /map_augmented               nav_msgs/OccupancyGrid  (latched) = /map + virtual obstacles as 100
// Services:
//   /virtual_obstacles/clear     std_srvs/Empty          forget all marks (also called on map reset)
//
// Marks are stored in map-frame meters (not cells) so they survive gmapping resizing the map,
// and expire after ~mark_lifetime seconds without being re-observed (objects on the floor move).

#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_srvs/Empty.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "jetauto_ultrasonic/safety_logic.h"

class ObstacleMarker
{
public:
  ObstacleMarker(ros::NodeHandle& nh, ros::NodeHandle& pnh) : tf_listener_(tf_buffer_)
  {
    pnh.param<std::string>("map_frame", map_frame_, "map");
    pnh.param<std::string>("sensor_frame", sensor_frame_, "ultrasonic_link");
    pnh.param("mark_radius", mark_radius_, 0.08);
    pnh.param("mark_lifetime", mark_lifetime_, 600.0);
    pnh.param("mark_rate", mark_rate_, 5.0);
    double merge;
    pnh.param("merge_distance", merge, 0.05);
    store_ = jetauto_ultrasonic::VirtualObstacleStore(merge);

    sub_map_ = nh.subscribe("map", 1, &ObstacleMarker::onMap, this);
    sub_block_ = nh.subscribe("ultrasonic/low_obstacle", 1, &ObstacleMarker::onBlock, this);
    sub_range_ = nh.subscribe("ultrasonic/filtered_range", 1, &ObstacleMarker::onRange, this);
    sub_add_ = nh.subscribe("virtual_obstacles/add", 20, &ObstacleMarker::onAdd, this);
    pub_ = nh.advertise<nav_msgs::OccupancyGrid>("map_augmented", 1, true);
    srv_clear_ = nh.advertiseService("virtual_obstacles/clear", &ObstacleMarker::onClear, this);
    timer_ = nh.createTimer(ros::Duration(1.0 / mark_rate_), &ObstacleMarker::onTimer, this);
  }

private:
  void onMap(const nav_msgs::OccupancyGrid::ConstPtr& m)
  {
    map_ = m;
    republish();
  }
  void onBlock(const std_msgs::Bool::ConstPtr& m) { blocked_ = m->data; }
  void onRange(const std_msgs::Float32::ConstPtr& m) { range_ = m->data; }

  bool addPoint(const geometry_msgs::PointStamped& p)
  {
    geometry_msgs::PointStamped out;
    try
    {
      out = tf_buffer_.transform(p, map_frame_, ros::Duration(0.1));
    }
    catch (const tf2::TransformException& e)
    {
      ROS_WARN_THROTTLE(5.0, "obstacle_marker: no TF %s -> %s: %s", p.header.frame_id.c_str(), map_frame_.c_str(),
                        e.what());
      return false;
    }
    const size_t before = store_.points().size();
    store_.add(out.point.x, out.point.y, ros::Time::now().toSec());
    if (store_.points().size() != before)
      ROS_INFO("obstacle_marker: new virtual obstacle at (%.2f, %.2f) from %s [%zu total]", out.point.x,
               out.point.y, p.header.frame_id.c_str(), store_.points().size());
    return true;
  }

  void onAdd(const geometry_msgs::PointStamped::ConstPtr& p)
  {
    if (addPoint(*p))
      republish();
  }

  bool onClear(std_srvs::Empty::Request&, std_srvs::Empty::Response&)
  {
    store_.clear();
    ROS_INFO("obstacle_marker: cleared all virtual obstacles");
    republish();
    return true;
  }

  void onTimer(const ros::TimerEvent&)
  {
    const size_t before = store_.points().size();
    store_.prune(ros::Time::now().toSec(), mark_lifetime_);
    bool dirty = store_.points().size() != before;

    if (blocked_ && std::isfinite(range_) && range_ > 0.0f)
    {
      geometry_msgs::PointStamped p;
      p.header.frame_id = sensor_frame_;
      p.header.stamp = ros::Time(0);  // latest available TF
      p.point.x = range_;
      const size_t n = store_.points().size();
      if (addPoint(p) && store_.points().size() != n)
        dirty = true;
    }
    if (dirty)
      republish();
  }

  void republish()
  {
    if (!map_)
      return;
    nav_msgs::OccupancyGrid out = *map_;
    store_.paint(out.data, out.info.width, out.info.height, out.info.resolution, out.info.origin.position.x,
                 out.info.origin.position.y, mark_radius_);
    pub_.publish(out);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  jetauto_ultrasonic::VirtualObstacleStore store_;
  nav_msgs::OccupancyGrid::ConstPtr map_;
  std::string map_frame_, sensor_frame_;
  double mark_radius_, mark_lifetime_, mark_rate_;
  bool blocked_ = false;
  float range_ = INFINITY;
  ros::Subscriber sub_map_, sub_block_, sub_range_, sub_add_;
  ros::Publisher pub_;
  ros::ServiceServer srv_clear_;
  ros::Timer timer_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "obstacle_marker");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  ObstacleMarker node(nh, pnh);
  ros::spin();
  return 0;
}

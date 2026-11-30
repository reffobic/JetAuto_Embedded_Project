// cmd_vel_safety_gate_node
// Robot-level safety layer: enforces "no driving into a low obstacle" for EVERY motion
// source (web dashboard, PS2 pad, Hiwonder keyboard teleop, move_base ...), not just the dashboard.
//
// Inputs (std_msgs/Bool flags; a flag older than ~flag_timeout counts as false):
//   ~forward_block_topics  default [/ultrasonic/low_obstacle]     -> no forward motion (vx > 0)
//   ~stop_topics           default []  (e.g. /human_detection/detected for task #1) -> full stop
//
// Two modes (~mode):
//   "override" (default, no changes to Hiwonder files needed):
//       Listens on ~watched_topics (default /jetauto_controller/cmd_vel and /cmd_vel). Whenever another
//       node publishes a command the gate must not allow, it immediately republishes the corrected
//       command on the same topic, so the chassis driver's last-received command is the safe one.
//       Also re-sends the corrected last command the moment the gate engages, because teleop nodes
//       often publish a command only once per key press.
//   "mux" (strict, needs one remap in the Hiwonder chassis launch file):
//       Motion sources publish to ~input_topic (default /jetauto_controller/cmd_vel_unsafe), the gate
//       publishes the filtered command on ~output_topic (default /jetauto_controller/cmd_vel).
//
// Outputs:
//   /safety_gate/state        std_msgs/String  CLEAR | FORWARD_BLOCKED | STOPPED (10 Hz + on change)
//   /safety_gate/intervened   std_msgs/Bool    true when the gate had to modify a real command

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>

#include "jetauto_ultrasonic/safety_logic.h"

using jetauto_ultrasonic::applyGate;
using jetauto_ultrasonic::Cmd;
using jetauto_ultrasonic::GateLevel;

namespace
{
Cmd fromMsg(const geometry_msgs::Twist& t)
{
  Cmd c;
  c.vx = t.linear.x;
  c.vy = t.linear.y;
  c.wz = t.angular.z;
  return c;
}

geometry_msgs::Twist toMsg(const Cmd& c, const geometry_msgs::Twist& tmpl)
{
  geometry_msgs::Twist t = tmpl;  // keep linear.z / angular.x,y untouched
  t.linear.x = c.vx;
  t.linear.y = c.vy;
  t.angular.z = c.wz;
  return t;
}

struct Flag
{
  bool value = false;
  ros::Time stamp;
};
}  // namespace

class SafetyGate
{
public:
  SafetyGate(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh)
  {
    pnh.param<std::string>("mode", mode_, "override");
    pnh.param("flag_timeout", flag_timeout_, 0.5);

    std::vector<std::string> fwd, stop;
    pnh.param("forward_block_topics", fwd, std::vector<std::string>{ "/ultrasonic/low_obstacle" });
    pnh.param("stop_topics", stop, std::vector<std::string>{});
    for (const auto& t : fwd)
      flag_subs_.push_back(subscribeFlag(t, fwd_flags_[t]));
    for (const auto& t : stop)
      flag_subs_.push_back(subscribeFlag(t, stop_flags_[t]));

    pub_state_ = nh.advertise<std_msgs::String>("safety_gate/state", 1, true);
    pub_intervened_ = nh.advertise<std_msgs::Bool>("safety_gate/intervened", 1);

    if (mode_ == "mux")
    {
      std::string in, out;
      pnh.param<std::string>("input_topic", in, "/jetauto_controller/cmd_vel_unsafe");
      pnh.param<std::string>("output_topic", out, "/jetauto_controller/cmd_vel");
      Channel& ch = channels_[out];
      ch.pub = nh.advertise<geometry_msgs::Twist>(out, 1);
      cmd_subs_.push_back(nh.subscribe<geometry_msgs::Twist>(
          in, 5, [this, out](const geometry_msgs::Twist::ConstPtr& m) { onMuxCmd(out, *m); }));
      ROS_INFO("safety_gate: MUX mode %s -> %s", in.c_str(), out.c_str());
    }
    else
    {
      std::vector<std::string> watched;
      pnh.param("watched_topics", watched,
                std::vector<std::string>{ "/jetauto_controller/cmd_vel", "/cmd_vel" });
      for (const auto& t : watched)
      {
        Channel& ch = channels_[t];
        ch.pub = nh.advertise<geometry_msgs::Twist>(t, 1);
        cmd_subs_.push_back(nh.subscribe<geometry_msgs::Twist>(
            t, 5, boost::function<void(const ros::MessageEvent<geometry_msgs::Twist const>&)>(
                      [this, t](const ros::MessageEvent<geometry_msgs::Twist const>& ev) { onWatchedCmd(t, ev); })));
        ROS_INFO("safety_gate: OVERRIDE mode watching %s", t.c_str());
      }
    }
    timer_ = nh.createTimer(ros::Duration(0.05), &SafetyGate::onTimer, this);
    publishState(true);
  }

private:
  struct Channel
  {
    ros::Publisher pub;
    geometry_msgs::Twist last;  // last command from a real source
    ros::Time last_time;
  };

  ros::Subscriber subscribeFlag(const std::string& topic, Flag& f)
  {
    Flag* fp = &f;  // std::map nodes are stable
    return nh_.subscribe<std_msgs::Bool>(topic, 1, [fp](const std_msgs::Bool::ConstPtr& m) {
      fp->value = m->data;
      fp->stamp = ros::Time::now();
    });
  }

  bool anyActive(const std::map<std::string, Flag>& flags, const ros::Time& now) const
  {
    for (const auto& kv : flags)
      if (kv.second.value && !kv.second.stamp.isZero() && (now - kv.second.stamp).toSec() < flag_timeout_)
        return true;
    return false;
  }

  GateLevel level(const ros::Time& now) const
  {
    if (anyActive(stop_flags_, now))
      return GateLevel::STOPPED;
    if (anyActive(fwd_flags_, now))
      return GateLevel::FORWARD_BLOCKED;
    return GateLevel::CLEAR;
  }

  void reportIntervention()
  {
    std_msgs::Bool b;
    b.data = true;
    pub_intervened_.publish(b);
    last_intervention_ = ros::Time::now();
    ROS_INFO_THROTTLE(2.0, "safety_gate: %s - command modified", jetauto_ultrasonic::toString(level_));
  }

  void onMuxCmd(const std::string& out, const geometry_msgs::Twist& m)
  {
    Channel& ch = channels_[out];
    ch.last = m;
    ch.last_time = ros::Time::now();
    bool changed = false;
    const Cmd safe = applyGate(fromMsg(m), level(ch.last_time), changed);
    ch.pub.publish(toMsg(safe, m));
    if (changed)
      reportIntervention();
  }

  void onWatchedCmd(const std::string& topic, const ros::MessageEvent<geometry_msgs::Twist const>& ev)
  {
    if (ev.getPublisherName() == ros::this_node::getName())
      return;  // our own correction echoing back
    const geometry_msgs::Twist& m = *ev.getMessage();
    Channel& ch = channels_[topic];
    ch.last = m;
    ch.last_time = ros::Time::now();
    bool changed = false;
    const Cmd safe = applyGate(fromMsg(m), level(ch.last_time), changed);
    if (changed)
    {
      ch.pub.publish(toMsg(safe, m));
      reportIntervention();
    }
  }

  void onTimer(const ros::TimerEvent&)
  {
    const ros::Time now = ros::Time::now();
    const GateLevel lv = level(now);
    if (lv != level_)
    {
      ROS_INFO("safety_gate: %s -> %s", jetauto_ultrasonic::toString(level_), jetauto_ultrasonic::toString(lv));
      level_ = lv;
      publishState(true);
      // Gate just engaged: correct the last command still "in force" on each channel
      // (teleop nodes may not publish again until the next key press).
      if (lv != GateLevel::CLEAR)
        for (auto& kv : channels_)
        {
          Channel& ch = kv.second;
          if (ch.last_time.isZero() || (now - ch.last_time).toSec() > 5.0)
            continue;
          bool changed = false;
          const Cmd safe = applyGate(fromMsg(ch.last), lv, changed);
          if (changed)
          {
            ch.pub.publish(toMsg(safe, ch.last));
            reportIntervention();
          }
        }
    }
    if (++tick_ % 2 == 0)
      publishState(false);
    std_msgs::Bool b;
    b.data = !last_intervention_.isZero() && (now - last_intervention_).toSec() < 0.3;
    if (!b.data)
      pub_intervened_.publish(b);
  }

  void publishState(bool /*force*/)
  {
    std_msgs::String s;
    s.data = jetauto_ultrasonic::toString(level_);
    pub_state_.publish(s);
  }

  ros::NodeHandle nh_;
  std::string mode_;
  double flag_timeout_;
  std::map<std::string, Flag> fwd_flags_, stop_flags_;
  std::map<std::string, Channel> channels_;
  std::vector<ros::Subscriber> flag_subs_, cmd_subs_;
  ros::Publisher pub_state_, pub_intervened_;
  ros::Timer timer_;
  GateLevel level_ = GateLevel::CLEAR;
  ros::Time last_intervention_;
  unsigned tick_ = 0;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "cmd_vel_safety_gate");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  SafetyGate gate(nh, pnh);
  ros::spin();
  return 0;
}

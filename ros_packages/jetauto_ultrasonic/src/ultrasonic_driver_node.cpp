// ultrasonic_driver_node
// Reads a front-mounted, low ultrasonic sensor and publishes sensor_msgs/Range
// on /ultrasonic/range (meters).
//
// Supported sensors (param ~driver):
//   "hiwonder_i2c" : Hiwonder "Glowy" I2C ultrasonic module (default addr 0x77).
//                    Protocol: write register 0x00, read 2 bytes little-endian = distance in mm.
//   "hcsr04"       : HC-SR04 on Jetson GPIO via sysfs (trigger + echo pins).
//                    ECHO is 5 V -> use a voltage divider / level shifter into the Jetson!
//   "none"         : publish nothing (lets you inject readings with `rostopic pub` for testing).

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <string>
#include <thread>

#include <ros/ros.h>
#include <sensor_msgs/Range.h>

namespace
{
using Clock = std::chrono::steady_clock;

class RangeSensor
{
public:
  virtual ~RangeSensor() {}
  virtual bool open() = 0;
  // Returns distance in meters; NaN on failed read, +inf if no echo (out of range).
  virtual double read() = 0;
};

// ---------------------------------------------------------------- Hiwonder I2C
class HiwonderI2C : public RangeSensor
{
public:
  HiwonderI2C(const std::string& dev, int addr) : dev_(dev), addr_(addr) {}
  ~HiwonderI2C() override
  {
    if (fd_ >= 0)
      ::close(fd_);
  }

  bool open() override
  {
    fd_ = ::open(dev_.c_str(), O_RDWR);
    if (fd_ < 0)
    {
      ROS_ERROR("ultrasonic: cannot open %s (try `ls /dev/i2c-*`, add user to i2c group)", dev_.c_str());
      return false;
    }
    if (ioctl(fd_, I2C_SLAVE, addr_) < 0)
    {
      ROS_ERROR("ultrasonic: cannot select I2C address 0x%02x on %s", addr_, dev_.c_str());
      return false;
    }
    ROS_INFO("ultrasonic: Hiwonder I2C sensor on %s @ 0x%02x", dev_.c_str(), addr_);
    return true;
  }

  double read() override
  {
    unsigned char reg = 0x00;
    unsigned char buf[2] = { 0, 0 };
    if (::write(fd_, &reg, 1) != 1 || ::read(fd_, buf, 2) != 2)
      return std::nan("");
    const int mm = buf[0] | (buf[1] << 8);
    if (mm <= 0)
      return std::nan("");
    if (mm >= 5000)  // module saturates at 5 m = no echo
      return INFINITY;
    return mm / 1000.0;
  }

private:
  std::string dev_;
  int addr_;
  int fd_ = -1;
};

// ---------------------------------------------------------------- HC-SR04 (sysfs GPIO)
class HCSR04 : public RangeSensor
{
public:
  HCSR04(int trig, int echo, double max_range) : trig_(trig), echo_(echo), max_range_(max_range) {}

  bool open() override
  {
    if (!exportPin(trig_, "out") || !exportPin(echo_, "in"))
      return false;
    trig_path_ = "/sys/class/gpio/gpio" + std::to_string(trig_) + "/value";
    echo_path_ = "/sys/class/gpio/gpio" + std::to_string(echo_) + "/value";
    echo_fd_ = ::open(echo_path_.c_str(), O_RDONLY);
    if (echo_fd_ < 0)
    {
      ROS_ERROR("ultrasonic: cannot open %s", echo_path_.c_str());
      return false;
    }
    writeFile(trig_path_, "0");
    ROS_INFO("ultrasonic: HC-SR04 trig=gpio%d echo=gpio%d", trig_, echo_);
    return true;
  }

  ~HCSR04() override
  {
    if (echo_fd_ >= 0)
      ::close(echo_fd_);
  }

  double read() override
  {
    // 10 us trigger pulse
    writeFile(trig_path_, "1");
    std::this_thread::sleep_for(std::chrono::microseconds(10));
    writeFile(trig_path_, "0");

    // Echo pulse width = round-trip time. Timeout ~ max_range round trip + margin.
    const auto timeout = std::chrono::microseconds(static_cast<int>(max_range_ * 2.0 / 343.0 * 1e6) + 2000);
    auto t0 = Clock::now();
    while (echoLevel() == 0)
      if (Clock::now() - t0 > std::chrono::milliseconds(30))
        return std::nan("");  // echo never started: sensor fault / wiring
    const auto start = Clock::now();
    while (echoLevel() == 1)
      if (Clock::now() - start > timeout)
        return INFINITY;  // no echo inside max range
    const double secs = std::chrono::duration<double>(Clock::now() - start).count();
    return secs * 343.0 / 2.0;
  }

private:
  int echoLevel()
  {
    char c = '0';
    lseek(echo_fd_, 0, SEEK_SET);
    if (::read(echo_fd_, &c, 1) != 1)
      return -1;
    return c == '1' ? 1 : 0;
  }

  static bool writeFile(const std::string& path, const std::string& v)
  {
    std::ofstream f(path);
    if (!f)
      return false;
    f << v;
    return static_cast<bool>(f);
  }

  static bool exportPin(int pin, const std::string& dir)
  {
    const std::string base = "/sys/class/gpio/gpio" + std::to_string(pin);
    if (access(base.c_str(), F_OK) != 0)
    {
      writeFile("/sys/class/gpio/export", std::to_string(pin));
      std::this_thread::sleep_for(std::chrono::milliseconds(100));  // udev sets permissions
    }
    if (!writeFile(base + "/direction", dir))
    {
      ROS_ERROR("ultrasonic: cannot configure gpio%d (need gpio group / sudo?)", pin);
      return false;
    }
    return true;
  }

  int trig_, echo_;
  double max_range_;
  std::string trig_path_, echo_path_;
  int echo_fd_ = -1;
};
}  // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "ultrasonic_driver");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string driver, i2c_dev, frame_id;
  int i2c_addr, trig_gpio, echo_gpio;
  double rate_hz, min_range, max_range, fov;
  pnh.param<std::string>("driver", driver, "hiwonder_i2c");
  pnh.param<std::string>("i2c_device", i2c_dev, "/dev/i2c-1");
  pnh.param("i2c_address", i2c_addr, 0x77);
  pnh.param("trigger_gpio", trig_gpio, 216);  // Jetson Nano header pin 7
  pnh.param("echo_gpio", echo_gpio, 50);      // Jetson Nano header pin 11
  pnh.param<std::string>("frame_id", frame_id, "ultrasonic_link");
  pnh.param("rate", rate_hz, 15.0);
  pnh.param("min_range", min_range, 0.02);
  pnh.param("max_range", max_range, 4.0);
  pnh.param("field_of_view", fov, 0.26);  // ~15 degrees

  ros::Publisher pub = nh.advertise<sensor_msgs::Range>("ultrasonic/range", 5);

  if (driver == "none")
  {
    ROS_WARN("ultrasonic: driver=none, not reading hardware (publish /ultrasonic/range yourself to test)");
    ros::spin();
    return 0;
  }

  std::unique_ptr<RangeSensor> sensor;
  if (driver == "hiwonder_i2c")
    sensor.reset(new HiwonderI2C(i2c_dev, i2c_addr));
  else if (driver == "hcsr04")
    sensor.reset(new HCSR04(trig_gpio, echo_gpio, max_range));
  else
  {
    ROS_FATAL("ultrasonic: unknown driver '%s' (use hiwonder_i2c | hcsr04 | none)", driver.c_str());
    return 1;
  }

  // Retry opening so the node survives being launched before the sensor is plugged in.
  while (ros::ok() && !sensor->open())
    ros::Duration(2.0).sleep();

  sensor_msgs::Range msg;
  msg.header.frame_id = frame_id;
  msg.radiation_type = sensor_msgs::Range::ULTRASOUND;
  msg.field_of_view = fov;
  msg.min_range = min_range;
  msg.max_range = max_range;

  int consecutive_fail = 0;
  ros::Rate rate(rate_hz);
  while (ros::ok())
  {
    double d = sensor->read();
    if (std::isnan(d))
    {
      if (++consecutive_fail % 30 == 0)
        ROS_WARN_THROTTLE(5.0, "ultrasonic: %d consecutive failed reads", consecutive_fail);
    }
    else
    {
      consecutive_fail = 0;
      // REP-117: +inf = nothing detected within range, -inf = closer than min_range.
      if (std::isfinite(d) && d > max_range)
        d = INFINITY;
      else if (std::isfinite(d) && d < min_range)
        d = -INFINITY;
      msg.header.stamp = ros::Time::now();
      msg.range = static_cast<float>(d);
      pub.publish(msg);
    }
    ros::spinOnce();
    rate.sleep();
  }
  return 0;
}

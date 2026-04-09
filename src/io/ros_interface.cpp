#include "io/ros_interface.h"

#include <cmath>
#include <cstdint>
#include <thread>

#include "tracking/pose_tracker.h"

namespace baton_mini_use_demo {

namespace {

std::mutex& throttleMutex() {
  static std::mutex mutex;
  return mutex;
}

std::unordered_map<std::string, double>& throttleLastSec() {
  static std::unordered_map<std::string, double> last_sec;
  return last_sec;
}

#ifndef BATON_USE_ROS
std::mutex& parameterMutex() {
  static std::mutex mutex;
  return mutex;
}

std::unordered_map<std::string, std::string>& parameterOverrides() {
  static std::unordered_map<std::string, std::string> overrides;
  return overrides;
}

bool& runningFlag() {
  static bool running = false;
  return running;
}
#endif

double sanitizeRateHz(double hz) { return hz > 0.0 ? hz : 1.0; }

}  // namespace

ROS_IO::LoopRate::LoopRate(double hz)
#ifdef BATON_USE_ROS
    : rate_(sanitizeRateHz(hz)) {}
#else
    : period_sec_(1.0 / sanitizeRateHz(hz)),
      next_wake_time_(std::chrono::steady_clock::now()) {}
#endif

void ROS_IO::LoopRate::sleep() {
#ifdef BATON_USE_ROS
  rate_.sleep();
#else
  next_wake_time_ +=
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(period_sec_));
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  if (next_wake_time_ > now) {
    std::this_thread::sleep_until(next_wake_time_);
  } else {
    next_wake_time_ = now;
  }
#endif
}

ROS_IO::ROS_IO()
#ifdef BATON_USE_ROS
#ifdef ROS2
    : wheel_odom_callback_() {}
#else
    : nh_(),
      pnh_("~"),
      wheel_odom_callback_() {}
#endif
#else
    : wheel_odom_callback_() {}
#endif

ROS_IO::~ROS_IO() {}

void ROS_IO::init(int argc, char** argv, const std::string& node_name) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  if (!rclcpp::ok()) {
    rclcpp::init(argc, argv);
  }
  if (!node()) {
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    node() = std::make_shared<rclcpp::Node>(node_name, options);
  }
#else
  ros::init(argc, argv, node_name);
#endif
#else
  {
    std::lock_guard<std::mutex> lock(parameterMutex());
    parameterOverrides().clear();
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i] ? argv[i] : "";
      if (arg.empty()) {
        continue;
      }

      size_t pos = std::string::npos;
      size_t separator_len = 0;
      std::string key_value = arg;
      if (key_value.compare(0, 2, "--") == 0) {
        key_value = key_value.substr(2);
      }

      pos = key_value.find(":=");
      if (pos != std::string::npos) {
        separator_len = 2;
      } else {
        pos = key_value.find('=');
        if (pos != std::string::npos) {
          separator_len = 1;
        }
      }

      if (pos == std::string::npos || separator_len == 0 || pos == 0) {
        continue;
      }

      const std::string key = key_value.substr(0, pos);
      const std::string value = key_value.substr(pos + separator_len);
      parameterOverrides()[key] = value;
    }
  }
  runningFlag() = true;
  (void)node_name;
#endif
}

void ROS_IO::shutdown() {
#ifdef BATON_USE_ROS
#ifdef ROS2
  node().reset();
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
#else
  ros::shutdown();
#endif
#else
  runningFlag() = false;
#endif
}

bool ROS_IO::ok() {
#ifdef BATON_USE_ROS
#ifdef ROS2
  return node() && rclcpp::ok();
#else
  return ros::ok();
#endif
#else
  return runningFlag();
#endif
}

void ROS_IO::spinOnce() {
#ifdef BATON_USE_ROS
#ifdef ROS2
  if (node()) {
    rclcpp::spin_some(node());
  }
#else
  ros::spinOnce();
#endif
#endif
}

double ROS_IO::nowSec() {
#ifdef BATON_USE_ROS
#ifdef ROS2
  return node() ? node()->get_clock()->now().seconds() : 0.0;
#else
  return ros::Time::now().toSec();
#endif
#else
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
#endif
}

double ROS_IO::steadyNowSec() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void ROS_IO::sleepForSeconds(double seconds) {
  if (seconds <= 0.0) {
    return;
  }
  std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

double ROS_IO::stampToSec(const RosStamp& stamp) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
#else
  return stamp.toSec();
#endif
#else
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
#endif
}

void ROS_IO::setStamp(ros_odom& msg, double stamp_sec) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  if (stamp_sec <= 0.0) {
    msg.header.stamp.sec = 0;
    msg.header.stamp.nanosec = 0;
    return;
  }

  const double floored = std::floor(stamp_sec);
  const int32_t sec = static_cast<int32_t>(floored);
  int64_t nanosec = static_cast<int64_t>(std::llround((stamp_sec - floored) * 1e9));
  if (nanosec >= 1000000000LL) {
    msg.header.stamp.sec = sec + 1;
    msg.header.stamp.nanosec = static_cast<uint32_t>(nanosec - 1000000000LL);
  } else {
    msg.header.stamp.sec = sec;
    msg.header.stamp.nanosec = static_cast<uint32_t>(std::max<int64_t>(0, nanosec));
  }
#else
  msg.header.stamp = ros::Time(stamp_sec);
#endif
#else
  if (stamp_sec <= 0.0) {
    msg.header.stamp.sec = 0;
    msg.header.stamp.nanosec = 0;
    return;
  }

  const double floored = std::floor(stamp_sec);
  const int32_t sec = static_cast<int32_t>(floored);
  int64_t nanosec = static_cast<int64_t>(std::llround((stamp_sec - floored) * 1e9));
  if (nanosec >= 1000000000LL) {
    msg.header.stamp.sec = sec + 1;
    msg.header.stamp.nanosec = static_cast<uint32_t>(nanosec - 1000000000LL);
  } else {
    msg.header.stamp.sec = sec;
    msg.header.stamp.nanosec = static_cast<uint32_t>(std::max<int64_t>(0, nanosec));
  }
#endif
}

bool ROS_IO::isZeroStampSec(double stamp_sec) { return stamp_sec <= 0.0; }

void ROS_IO::initControlInterface(const std::string& cmd_vel_topic,
                                  const std::string& odom_topic,
                                  const std::string& wheel_odom_topic,
                                  const WheelOdomCallback& wheel_odom_callback) {
  wheel_odom_callback_ = wheel_odom_callback;

#ifdef BATON_USE_ROS
#ifdef ROS2
  cmd_vel_pub_ = node()->create_publisher<ros_twist>(cmd_vel_topic, 10);
  odom_pub_ = node()->create_publisher<ros_odom>(odom_topic, 20);
  if (!wheel_odom_topic.empty()) {
    wheel_odom_sub_ = node()->create_subscription<ros_odom>(
        wheel_odom_topic,
        rclcpp::QoS(rclcpp::KeepLast(50)),
        std::bind(&ROS_IO::handleWheelOdom, this, std::placeholders::_1));
  }
#else
  cmd_vel_pub_ = nh_.advertise<ros_twist>(cmd_vel_topic, 10);
  odom_pub_ = nh_.advertise<ros_odom>(odom_topic, 20);
  if (!wheel_odom_topic.empty()) {
    wheel_odom_sub_ = nh_.subscribe(wheel_odom_topic, 50, &ROS_IO::handleWheelOdom, this);
  }
#endif
#else
  (void)cmd_vel_topic;
  (void)odom_topic;
  (void)wheel_odom_topic;
#endif
}

void ROS_IO::publishCmdVel(double vx, double wz) {
#ifdef BATON_USE_ROS
  ros_twist cmd;
  cmd.linear.x = vx;
  cmd.angular.z = wz;
#ifdef ROS2
  if (cmd_vel_pub_) {
    cmd_vel_pub_->publish(cmd);
  }
#else
  cmd_vel_pub_.publish(cmd);
#endif
#else
  (void)vx;
  (void)wz;
#endif
}

void ROS_IO::publishOdom(const PoseState& pose) {
#ifdef BATON_USE_ROS
  ros_odom msg;
  setStamp(msg, pose.stamp_sec);
  msg.header.frame_id = "odom";

  msg.pose.pose.position.x = pose.px;
  msg.pose.pose.position.y = pose.py;
  msg.pose.pose.position.z = pose.pz;
  msg.pose.pose.orientation.x = pose.qx;
  msg.pose.pose.orientation.y = pose.qy;
  msg.pose.pose.orientation.z = pose.qz;
  msg.pose.pose.orientation.w = pose.qw;

  msg.twist.twist.linear.x = pose.lx;
  msg.twist.twist.linear.y = pose.ly;
  msg.twist.twist.linear.z = pose.lz;
  msg.twist.twist.angular.x = pose.ax;
  msg.twist.twist.angular.y = pose.ay;
  msg.twist.twist.angular.z = pose.az;

#ifdef ROS2
  if (odom_pub_) {
    odom_pub_->publish(msg);
  }
#else
  odom_pub_.publish(msg);
#endif
#else
  (void)pose;
#endif
}

void ROS_IO::handleWheelOdom(OdomConstPtrRef msg) {
  if (wheel_odom_callback_) {
    wheel_odom_callback_(msg);
  }
}

bool ROS_IO::shouldLogThrottle(const std::string& throttle_key, double period_sec) {
  if (period_sec <= 0.0) {
    return true;
  }

  const double now_sec = steadyNowSec();
  std::lock_guard<std::mutex> lock(throttleMutex());
  std::unordered_map<std::string, double>& last_sec_map = throttleLastSec();
  const std::unordered_map<std::string, double>::iterator it = last_sec_map.find(throttle_key);
  if (it == last_sec_map.end() || (now_sec - it->second) >= period_sec) {
    last_sec_map[throttle_key] = now_sec;
    return true;
  }
  return false;
}

bool ROS_IO::getParameterOverride(const std::string& name, std::string& value) {
#ifdef BATON_USE_ROS
  (void)name;
  (void)value;
  return false;
#else
  std::lock_guard<std::mutex> lock(parameterMutex());
  const std::unordered_map<std::string, std::string>& overrides = parameterOverrides();
  const std::unordered_map<std::string, std::string>::const_iterator it = overrides.find(name);
  if (it == overrides.end()) {
    return false;
  }
  value = it->second;
  return true;
#endif
}

#ifdef BATON_USE_ROS
#ifdef ROS2
rclcpp::Node::SharedPtr& ROS_IO::node() {
  static rclcpp::Node::SharedPtr node_ptr;
  return node_ptr;
}

rclcpp::Logger ROS_IO::logger() {
  return node() ? node()->get_logger() : rclcpp::get_logger("baton_mini_use_demo");
}
#endif
#endif

}  // namespace baton_mini_use_demo

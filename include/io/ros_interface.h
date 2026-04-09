#pragma once

#include <chrono>
#include <cstdio>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>

#ifdef BATON_USE_ROS
#ifdef ROS2
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#else
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#endif
#endif

namespace baton_mini_use_demo {

struct PoseState;

#ifdef BATON_USE_ROS
#ifdef ROS2
using ros_nh = rclcpp::Node::SharedPtr;
using ros_odom = nav_msgs::msg::Odometry;
using ros_twist = geometry_msgs::msg::Twist;
using OdomConstPtrRef = const nav_msgs::msg::Odometry::ConstSharedPtr&;
using RosStamp = builtin_interfaces::msg::Time;
#else
using ros_nh = ros::NodeHandle;
using ros_odom = nav_msgs::Odometry;
using ros_twist = geometry_msgs::Twist;
using OdomConstPtrRef = const nav_msgs::Odometry::ConstPtr&;
using RosStamp = ros::Time;
#endif
#else
struct DummyStamp {
  int32_t sec = 0;
  uint32_t nanosec = 0;
};

struct DummyVector3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct DummyQuaternion {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double w = 1.0;
};

struct DummyPoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct DummyPose {
  DummyPoint position;
  DummyQuaternion orientation;
};

struct DummyPoseWithCovariance {
  DummyPose pose;
};

struct DummyTwist {
  DummyVector3 linear;
  DummyVector3 angular;
};

struct DummyTwistWithCovariance {
  DummyTwist twist;
};

struct DummyHeader {
  DummyStamp stamp;
  std::string frame_id;
};

struct DummyOdometry {
  DummyHeader header;
  DummyPoseWithCovariance pose;
  DummyTwistWithCovariance twist;
};

using ros_nh = int;
using ros_odom = DummyOdometry;
using ros_twist = DummyTwist;
using OdomConstPtrRef = const std::shared_ptr<const DummyOdometry>&;
using RosStamp = DummyStamp;
#endif

namespace detail {

template <typename ParameterT>
bool convertParameterValue(const std::string& raw, ParameterT& value) {
  std::istringstream iss(raw);
  ParameterT parsed;
  iss >> std::boolalpha >> parsed;
  if (iss.fail()) {
    return false;
  }
  iss >> std::ws;
  if (!iss.eof()) {
    return false;
  }
  value = parsed;
  return true;
}

template <>
inline bool convertParameterValue<std::string>(const std::string& raw, std::string& value) {
  value = raw;
  return true;
}

template <>
inline bool convertParameterValue<bool>(const std::string& raw, bool& value) {
  std::string lowered;
  lowered.reserve(raw.size());
  for (std::string::const_iterator it = raw.begin(); it != raw.end(); ++it) {
    const char ch = *it;
    if (ch >= 'A' && ch <= 'Z') {
      lowered.push_back(static_cast<char>(ch - 'A' + 'a'));
    } else {
      lowered.push_back(ch);
    }
  }

  if (lowered == "1" || lowered == "true" || lowered == "on" || lowered == "yes") {
    value = true;
    return true;
  }
  if (lowered == "0" || lowered == "false" || lowered == "off" || lowered == "no") {
    value = false;
    return true;
  }
  return false;
}

}  // namespace detail

class ROS_IO {
public:
  class LoopRate {
  public:
    explicit LoopRate(double hz);
    void sleep();

  private:
#ifdef BATON_USE_ROS
#ifdef ROS2
    rclcpp::Rate rate_;
#else
    ros::Rate rate_;
#endif
#else
    double period_sec_;
    std::chrono::steady_clock::time_point next_wake_time_;
#endif
  };

  using WheelOdomCallback = std::function<void(OdomConstPtrRef)>;

  ROS_IO();
  ~ROS_IO();

  static void init(int argc, char** argv, const std::string& node_name);
  static void shutdown();
  static bool ok();
  static void spinOnce();

  static double nowSec();
  static double steadyNowSec();
  static void sleepForSeconds(double seconds);

  static double stampToSec(const RosStamp& stamp);
  static void setStamp(ros_odom& msg, double stamp_sec);
  static bool isZeroStampSec(double stamp_sec);

  template <typename ParameterT>
  void param(const std::string& name, ParameterT& value, const ParameterT& default_value);

  void initControlInterface(const std::string& cmd_vel_topic,
                            const std::string& odom_topic,
                            const std::string& wheel_odom_topic,
                            const WheelOdomCallback& wheel_odom_callback);
  void publishCmdVel(double vx, double wz);
  void publishOdom(const PoseState& pose);

  static void info(const char* message);

  template <typename... Args>
  static void info(const char* format, Args... args);

  static void warn(const char* message);

  template <typename... Args>
  static void warn(const char* format, Args... args);

  static void error(const char* message);

  template <typename... Args>
  static void error(const char* format, Args... args);

  static void fatal(const char* message);

  template <typename... Args>
  static void fatal(const char* format, Args... args);

  template <typename... Args>
  static void infoThrottle(const char* throttle_key,
                           double period_sec,
                           const char* format,
                           Args... args);

  template <typename... Args>
  static void warnThrottle(const char* throttle_key,
                           double period_sec,
                           const char* format,
                           Args... args);

  template <typename... Args>
  static void errorThrottle(const char* throttle_key,
                            double period_sec,
                            const char* format,
                            Args... args);

private:
  void handleWheelOdom(OdomConstPtrRef msg);
  static bool shouldLogThrottle(const std::string& throttle_key, double period_sec);
  static bool getParameterOverride(const std::string& name, std::string& value);

#ifdef BATON_USE_ROS
#ifdef ROS2
  static rclcpp::Node::SharedPtr& node();
  static rclcpp::Logger logger();

  rclcpp::Publisher<ros_twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<ros_odom>::SharedPtr odom_pub_;
  rclcpp::Subscription<ros_odom>::SharedPtr wheel_odom_sub_;
#else
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Publisher cmd_vel_pub_;
  ros::Publisher odom_pub_;
  ros::Subscriber wheel_odom_sub_;
#endif
#endif

  WheelOdomCallback wheel_odom_callback_;
};

template <typename ParameterT>
void ROS_IO::param(const std::string& name,
                   ParameterT& value,
                   const ParameterT& default_value) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  if (!node()->has_parameter(name)) {
    node()->declare_parameter<ParameterT>(name, default_value);
  }
  value = node()->get_parameter(name).template get_value<ParameterT>();
#else
  pnh_.param<ParameterT>(name, value, default_value);
#endif
#else
  std::string raw_value;
  if (getParameterOverride(name, raw_value) &&
      detail::convertParameterValue<ParameterT>(raw_value, value)) {
    return;
  }
  value = default_value;
#endif
}

inline void ROS_IO::info(const char* message) { info("%s", message ? message : ""); }

template <typename... Args>
void ROS_IO::info(const char* format, Args... args) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  RCLCPP_INFO(logger(), format, args...);
#else
  ROS_INFO(format, args...);
#endif
#else
  std::fprintf(stdout, "[INFO] ");
  std::fprintf(stdout, format ? format : "", args...);
  std::fprintf(stdout, "\n");
  std::fflush(stdout);
#endif
}

inline void ROS_IO::warn(const char* message) { warn("%s", message ? message : ""); }

template <typename... Args>
void ROS_IO::warn(const char* format, Args... args) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  RCLCPP_WARN(logger(), format, args...);
#else
  ROS_WARN(format, args...);
#endif
#else
  std::fprintf(stderr, "[WARN] ");
  std::fprintf(stderr, format ? format : "", args...);
  std::fprintf(stderr, "\n");
  std::fflush(stderr);
#endif
}

inline void ROS_IO::error(const char* message) { error("%s", message ? message : ""); }

template <typename... Args>
void ROS_IO::error(const char* format, Args... args) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  RCLCPP_ERROR(logger(), format, args...);
#else
  ROS_ERROR(format, args...);
#endif
#else
  std::fprintf(stderr, "[ERROR] ");
  std::fprintf(stderr, format ? format : "", args...);
  std::fprintf(stderr, "\n");
  std::fflush(stderr);
#endif
}

inline void ROS_IO::fatal(const char* message) { fatal("%s", message ? message : ""); }

template <typename... Args>
void ROS_IO::fatal(const char* format, Args... args) {
#ifdef BATON_USE_ROS
#ifdef ROS2
  RCLCPP_FATAL(logger(), format, args...);
#else
  ROS_FATAL(format, args...);
#endif
#else
  std::fprintf(stderr, "[FATAL] ");
  std::fprintf(stderr, format ? format : "", args...);
  std::fprintf(stderr, "\n");
  std::fflush(stderr);
#endif
}

template <typename... Args>
void ROS_IO::infoThrottle(const char* throttle_key,
                          double period_sec,
                          const char* format,
                          Args... args) {
  if (shouldLogThrottle(throttle_key ? throttle_key : "", period_sec)) {
    info(format, args...);
  }
}

template <typename... Args>
void ROS_IO::warnThrottle(const char* throttle_key,
                          double period_sec,
                          const char* format,
                          Args... args) {
  if (shouldLogThrottle(throttle_key ? throttle_key : "", period_sec)) {
    warn(format, args...);
  }
}

template <typename... Args>
void ROS_IO::errorThrottle(const char* throttle_key,
                           double period_sec,
                           const char* format,
                           Args... args) {
  if (shouldLogThrottle(throttle_key ? throttle_key : "", period_sec)) {
    error(format, args...);
  }
}

}  // namespace baton_mini_use_demo

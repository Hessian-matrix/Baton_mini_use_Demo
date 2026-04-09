#include "control/baton_mini_simple_controller.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <net/if.h>
#include <poll.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <limits>
#include <sstream>

#include "math/planar_math.h"

#ifdef ROS_INFO
#undef ROS_INFO
#endif
#ifdef ROS_WARN
#undef ROS_WARN
#endif
#ifdef ROS_ERROR
#undef ROS_ERROR
#endif
#ifdef ROS_FATAL
#undef ROS_FATAL
#endif
#ifdef ROS_WARN_THROTTLE
#undef ROS_WARN_THROTTLE
#endif
#ifdef ROS_ERROR_THROTTLE
#undef ROS_ERROR_THROTTLE
#endif

#define BATON_STRINGIFY_DETAIL(value) #value
#define BATON_STRINGIFY(value) BATON_STRINGIFY_DETAIL(value)
#define ROS_INFO(...) ::baton_mini_use_demo::ROS_IO::info(__VA_ARGS__)
#define ROS_WARN(...) ::baton_mini_use_demo::ROS_IO::warn(__VA_ARGS__)
#define ROS_ERROR(...) ::baton_mini_use_demo::ROS_IO::error(__VA_ARGS__)
#define ROS_FATAL(...) ::baton_mini_use_demo::ROS_IO::fatal(__VA_ARGS__)
#define ROS_WARN_THROTTLE(period, ...) \
  ::baton_mini_use_demo::ROS_IO::warnThrottle(__FILE__ ":" BATON_STRINGIFY(__LINE__), period, __VA_ARGS__)
#define ROS_ERROR_THROTTLE(period, ...) \
  ::baton_mini_use_demo::ROS_IO::errorThrottle(__FILE__ ":" BATON_STRINGIFY(__LINE__), period, __VA_ARGS__)

namespace baton_mini_use_demo {

namespace {

constexpr int kStreamChannel = 1;
constexpr double kDefaultLinearTolerance = 0.03;
constexpr double kLinearCompletionToleranceCap = 0.02;
constexpr double kLinearYawGain = 1.5;
constexpr double kLinearCrossTrackGain = 2.0;
constexpr double kLinearCrossTrackMaxDeg = 12.0;
constexpr double kLinearHeadingSlowdownDeg = 15.0;
constexpr double kLinearHeadingStopDeg = 45.0;
constexpr double kLinearSlowdownResponseTimeSec = 0.4;
constexpr double kLinearMinSpeed = 0.04;
constexpr double kBatonPoseLogIntervalSec = 0.02;
constexpr double kWheelOdomLogIntervalSec = 0.02;
constexpr double kRotationProgressJumpGuardDeg = 45.0;
constexpr double kPoseAbsLimit = 1000.0;
constexpr double kCalibrationLinearMotionMin = 0.01;
constexpr double kCalibrationAngularMotionMin = 0.05;
constexpr double kCalibrationMotionHoldSec = 0.20;
constexpr double kLocalInterfaceDetectWaitSec = 3.0;
constexpr double kLocalInterfaceDetectRetryIntervalSec = 0.25;
constexpr double kLocalInterfaceStaticApplyWaitSec = 1.0;
constexpr int kLocalInterfaceStaticPrefixLen = 24;
constexpr int kLocalInterfaceStaticHostOctet = 13;

struct StreamPosePacket {
  float px;
  float py;
  float pz;
  float qx;
  float qy;
  float qz;
  float qw;
};

struct StreamSpeedPacket {
  float lx;
  float ly;
  float lz;
  float ax;
  float ay;
  float az;
};

const char* systemStateName(int state) {
  switch (state) {
    case ready:
      return "ready";
    case stereo3_initializing:
      return "initializing";
    case stereo3_running:
      return "running";
    default:
      return "unknown";
  }
}

bool isAlgorithmActiveState(int state) {
  return state == static_cast<int>(stereo3_initializing) ||
         state == static_cast<int>(stereo3_running);
}

bool isAlgorithmRunningState(int state) {
  return state == static_cast<int>(stereo3_running);
}

bool isFinite(double v) { return std::isfinite(v); }

bool isPoseReasonable(const PoseState& pose) {
  return isFinite(pose.px) && isFinite(pose.py) && isFinite(pose.pz) &&
         isFinite(pose.qx) && isFinite(pose.qy) && isFinite(pose.qz) && isFinite(pose.qw) &&
         isFinite(pose.lx) && isFinite(pose.ly) && isFinite(pose.lz) && isFinite(pose.ax) &&
         isFinite(pose.ay) && isFinite(pose.az) && std::fabs(pose.px) < kPoseAbsLimit &&
         std::fabs(pose.py) < kPoseAbsLimit && std::fabs(pose.pz) < kPoseAbsLimit;
}

bool isValidIpv4(const std::string& ip) {
  struct in_addr addr;
  return ::inet_pton(AF_INET, ip.c_str(), &addr) == 1;
}

bool parseIpv4Octets(const std::string& ip, int octets[4]) {
  struct in_addr addr;
  if (::inet_pton(AF_INET, ip.c_str(), &addr) != 1) {
    return false;
  }

  const uint32_t host_order = ntohl(addr.s_addr);
  octets[0] = static_cast<int>((host_order >> 24) & 0xff);
  octets[1] = static_cast<int>((host_order >> 16) & 0xff);
  octets[2] = static_cast<int>((host_order >> 8) & 0xff);
  octets[3] = static_cast<int>(host_order & 0xff);
  return true;
}

std::string buildIpv4String(int a, int b, int c, int d) {
  std::ostringstream oss;
  oss << a << '.' << b << '.' << c << '.' << d;
  return oss.str();
}

std::string deriveStaticInterfaceIpv4(const std::string& server_ip) {
  int octets[4] = {0, 0, 0, 0};
  if (!parseIpv4Octets(server_ip, octets)) {
    return std::string();
  }

  int host_octet = kLocalInterfaceStaticHostOctet;
  if (octets[3] == host_octet) {
    host_octet = (host_octet == 254) ? 13 : host_octet + 1;
  }
  return buildIpv4String(octets[0], octets[1], octets[2], host_octet);
}

const char* ipToolPath() {
  if (::access("/sbin/ip", X_OK) == 0) {
    return "/sbin/ip";
  }
  if (::access("/usr/sbin/ip", X_OK) == 0) {
    return "/usr/sbin/ip";
  }
  return "ip";
}

bool runShellCommand(const std::string& cmd) {
  const int ret = std::system(cmd.c_str());
  return ret == 0;
}

bool configureInterfaceIpv4(const std::string& ifname,
                            const std::string& ip,
                            int prefix_len) {
  if (ifname.empty() || !isValidIpv4(ip) || prefix_len <= 0) {
    return false;
  }

  std::ostringstream up_cmd;
  up_cmd << ipToolPath() << " link set dev " << ifname << " up >/dev/null 2>&1";
  if (!runShellCommand(up_cmd.str())) {
    return false;
  }

  std::ostringstream addr_cmd;
  addr_cmd << ipToolPath() << " addr replace " << ip << "/" << prefix_len << " dev " << ifname
           << " >/dev/null 2>&1";
  return runShellCommand(addr_cmd.str());
}

bool removeInterfaceIpv4(const std::string& ifname,
                         const std::string& ip,
                         int prefix_len) {
  if (ifname.empty() || !isValidIpv4(ip) || prefix_len <= 0) {
    return false;
  }

  std::ostringstream addr_cmd;
  addr_cmd << ipToolPath() << " addr del " << ip << "/" << prefix_len << " dev " << ifname
           << " >/dev/null 2>&1";
  return runShellCommand(addr_cmd.str());
}

bool detectLocalIpByInterface(const std::string& ifname, std::string& out_ip) {
  if (ifname.empty()) {
    return false;
  }

  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    return false;
  }

  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);

  if (::ioctl(fd, SIOCGIFADDR, &ifr) < 0) {
    ::close(fd);
    return false;
  }

  auto* addr = reinterpret_cast<struct sockaddr_in*>(&ifr.ifr_addr);
  char ip_buf[INET_ADDRSTRLEN] = {0};
  if (!::inet_ntop(AF_INET, &addr->sin_addr, ip_buf, sizeof(ip_buf))) {
    ::close(fd);
    return false;
  }

  out_ip = ip_buf;
  ::close(fd);
  return true;
}

bool detectLocalIpByInterfaceWithRetry(const std::string& ifname,
                                       double wait_timeout_sec,
                                       double retry_interval_sec,
                                       std::string& out_ip) {
  if (detectLocalIpByInterface(ifname, out_ip)) {
    return true;
  }
  if (wait_timeout_sec <= 0.0) {
    return false;
  }

  const double deadline_sec = ROS_IO::steadyNowSec() + wait_timeout_sec;
  const double retry_sleep_sec = std::max(0.05, retry_interval_sec);
  while (ROS_IO::steadyNowSec() < deadline_sec) {
    ROS_IO::sleepForSeconds(retry_sleep_sec);
    if (detectLocalIpByInterface(ifname, out_ip)) {
      return true;
    }
  }
  return detectLocalIpByInterface(ifname, out_ip);
}

bool detectLocalIpByRoute(const std::string& server_ip, int server_port, std::string& out_ip) {
  if (!isValidIpv4(server_ip)) {
    return false;
  }

  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) {
    return false;
  }

  struct sockaddr_in remote_addr;
  std::memset(&remote_addr, 0, sizeof(remote_addr));
  remote_addr.sin_family = AF_INET;
  remote_addr.sin_port = htons(server_port > 0 ? server_port : 8000);
  if (::inet_pton(AF_INET, server_ip.c_str(), &remote_addr.sin_addr) != 1) {
    ::close(fd);
    return false;
  }

  if (::connect(fd, reinterpret_cast<struct sockaddr*>(&remote_addr), sizeof(remote_addr)) < 0) {
    ::close(fd);
    return false;
  }

  struct sockaddr_in local_addr;
  std::memset(&local_addr, 0, sizeof(local_addr));
  socklen_t local_len = sizeof(local_addr);
  if (::getsockname(fd, reinterpret_cast<struct sockaddr*>(&local_addr), &local_len) < 0) {
    ::close(fd);
    return false;
  }

  char ip_buf[INET_ADDRSTRLEN] = {0};
  if (!::inet_ntop(AF_INET, &local_addr.sin_addr, ip_buf, sizeof(ip_buf))) {
    ::close(fd);
    return false;
  }

  out_ip = ip_buf;
  ::close(fd);
  return true;
}

bool ensureDirectoryExists(const std::string& path) {
  if (path.empty()) {
    return false;
  }

  std::string current;
  if (path[0] == '/') {
    current = "/";
  }

  size_t pos = (path[0] == '/') ? 1 : 0;
  while (pos <= path.size()) {
    const size_t next = path.find('/', pos);
    const std::string part = path.substr(pos, next == std::string::npos ? std::string::npos
                                                                         : next - pos);
    if (!part.empty()) {
      if (!current.empty() && current[current.size() - 1] != '/') {
        current += "/";
      }
      current += part;
      if (::mkdir(current.c_str(), 0775) != 0 && errno != EEXIST) {
        return false;
      }
    }
    if (next == std::string::npos) {
      break;
    }
    pos = next + 1;
  }
  return true;
}

std::string defaultLogRootDir() {
  const char* home = std::getenv("HOME");
  if (home && home[0] != '\0') {
    return std::string(home) + "/.ros/baton_mini_odom_nav_demo_logs";
  }
  return "/tmp/baton_mini_odom_nav_demo_logs";
}

std::string defaultExtrinsicFilePath() {
  const char* home = std::getenv("HOME");
  if (home && home[0] != '\0') {
    return std::string(home) + "/.ros/baton_mini_odom_nav_demo/extrinsic_2d.txt";
  }
  return "/tmp/baton_mini_odom_nav_demo/extrinsic_2d.txt";
}

std::string parentDirectory(const std::string& path) {
  const size_t pos = path.find_last_of('/');
  if (pos == std::string::npos) {
    return std::string();
  }
  return path.substr(0, pos);
}

std::string makeLogSessionName() {
  std::time_t now = std::time(nullptr);
  struct tm local_tm;
  std::memset(&local_tm, 0, sizeof(local_tm));
  localtime_r(&now, &local_tm);

  char buffer[64] = {0};
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local_tm);

  std::ostringstream oss;
  oss << buffer << "_pid" << static_cast<long>(::getpid());
  return oss.str();
}

double msgYawFromOdom(const ros_odom& msg) {
  return yawFromQuaternion(msg.pose.pose.orientation.x,
                           msg.pose.pose.orientation.y,
                           msg.pose.pose.orientation.z,
                           msg.pose.pose.orientation.w);
}

void appendOptionalCsvDouble(std::ostream& os, bool has_value, double value) {
  if (has_value) {
    os << value;
  }
}

}  // namespace

BatonMiniSimpleController::BatonMiniSimpleController()
    : ros_io_(new ROS_IO()),
      command_port_(8000),
      linear_speed_(0.15),
      linear_tolerance_(kDefaultLinearTolerance),
      min_linear_completion_tolerance_(0.02),
      linear_target_rebound_threshold_(0.01),
      min_linear_command_distance_(0.02),
      short_move_tolerance_ratio_(0.20),
      angular_speed_(0.5),
      yaw_tolerance_deg_(2.0),
      command_timeout_sec_(30.0),
      pose_stale_timeout_sec_(1.0),
      linear_no_progress_timeout_sec_(2.0),
      linear_reach_confirm_cycles_(3),
      control_rate_(20.0),
      wait_ready_timeout_(20.0),
      enable_auto_algo_restart_(true),
      initializing_stuck_timeout_(15.0),
      restart_cooldown_(5.0),
      max_init_restart_times_(5),
      local_interface_("usb0"),
      enable_fast_odom_tcp_(true),
      fast_odom_port_(9994),
      fast_odom_switch_retry_interval_(5.0),
      local_ip_manual_override_(false),
      local_interface_static_ip_applied_(false),
      local_interface_static_prefix_len_(kLocalInterfaceStaticPrefixLen),
      extrinsic_file_path_(defaultExtrinsicFilePath()),
      extrinsic_max_samples_(400),
      extrinsic_solve_interval_sec_(0.5),
      extrinsic_match_time_tolerance_sec_(0.06),
      extrinsic_min_pair_translation_(0.04),
      extrinsic_min_pair_rotation_deg_(3.0),
      extrinsic_translation_observable_rotation_deg_(10.0),
      extrinsic_translation_observable_travel_(0.08),
      extrinsic_min_motion_pairs_(8),
      extrinsic_residual_threshold_(0.05),
      extrinsic_stable_yaw_deg_(1.5),
      extrinsic_stable_translation_(0.03),
      extrinsic_stable_cycles_(3),
      control_extrinsic_activate_stable_cycles_(6),
      control_extrinsic_replace_stable_cycles_(8),
      control_extrinsic_replace_yaw_deg_(0.75),
      control_extrinsic_replace_translation_(0.02),
      extrinsic_initial_yaw_deg_(90.0),
      extrinsic_initial_tx_(0.0),
      extrinsic_initial_ty_(0.0),
      prior_validation_min_travel_(0.15),
      prior_validation_yaw_deg_(3.0),
      prior_validation_translation_(0.05),
      prior_validation_residual_scale_(1.5),
      extrinsic_save_interval_sec_(2.0),
      print_device_status_(false),
      smart_status_log_period_(10.0),
      enable_terminal_control_(true),
      enable_csv_logging_(true),
      enable_console_debug_logging_(false),
      terminal_input_fd_(STDIN_FILENO),
      owns_terminal_input_fd_(false),
      stream_handle_(nullptr),
      sdk_initialized_(false),
      logged_in_(false),
      stream_connected_(false),
      algorithm_start_sent_(false),
      fast_odom_switch_on_(false),
      stop_sent_(false),
      shutdown_done_(false),
      algo_restart_count_(0),
      waiting_localization_logged_(false),
      waiting_control_pose_logged_(false),
      waiting_running_logged_(false),
      waiting_calibration_logged_(false),
      using_visual_control_(false),
      calibration_collecting_enabled_(false),
      terminal_input_thread_running_(false),
      initializing_since_sec_(0.0),
      last_calibration_motion_rx_sec_(0.0),
      last_fast_raw_rx_sec_(0.0),
      last_stream_raw_rx_sec_(0.0),
      command_seq_(0),
      has_state_frame_(false),
      got_stream_pose_(false),
      got_fast_pose_(false),
      system_state_(-1) {
  control_extrinsic_state_.active = false;
  control_extrinsic_state_.dirty = false;
  control_extrinsic_state_.yaw_rad = 0.0;
  control_extrinsic_state_.tx = 0.0;
  control_extrinsic_state_.ty = 0.0;
  control_extrinsic_state_.residual = std::numeric_limits<double>::infinity();
  loaded_prior_extrinsic_state_.available = false;
  loaded_prior_extrinsic_state_.validated_for_control = false;
  loaded_prior_extrinsic_state_.yaw_rad = 0.0;
  loaded_prior_extrinsic_state_.tx = 0.0;
  loaded_prior_extrinsic_state_.ty = 0.0;
  loaded_prior_extrinsic_state_.residual = std::numeric_limits<double>::infinity();
}

BatonMiniSimpleController::~BatonMiniSimpleController() { shutdown(); }

bool BatonMiniSimpleController::init() {
  ros_io_->param<std::string>("server_ip", server_ip_, "192.168.1.10");
  ros_io_->param<std::string>("local_ip", local_ip_, "");
  ros_io_->param<std::string>("local_interface", local_interface_, "usb0");
  ros_io_->param<std::string>("cmd_vel_topic", cmd_vel_topic_, "/cmd_vel");
  ros_io_->param<std::string>("odom_topic", odom_topic_, "/baton_mini_odom_nav_demo/odometry");
  ros_io_->param<std::string>("wheel_odom_topic", wheel_odom_topic_, "/odom");
  ros_io_->param<std::string>("log_root_dir", log_root_dir_, defaultLogRootDir());

  ros_io_->param<double>("linear_speed", linear_speed_, 0.15);
  ros_io_->param<double>("min_linear_command_distance", min_linear_command_distance_, 0.02);
  ros_io_->param<double>("angular_speed", angular_speed_, 0.5);
  ros_io_->param<double>("yaw_tolerance_deg", yaw_tolerance_deg_, 2.0);
  ros_io_->param<double>("command_timeout_sec", command_timeout_sec_, 30.0);
  ros_io_->param<bool>("enable_fast_odom_tcp", enable_fast_odom_tcp_, true);
  ros_io_->param<std::string>("local_interface_static_ip", local_interface_static_ip_config_, "");
  ros_io_->param<int>("local_interface_static_prefix_len",
                      local_interface_static_prefix_len_,
                      kLocalInterfaceStaticPrefixLen);

  ros_io_->param<std::string>("extrinsic_file_path", extrinsic_file_path_, defaultExtrinsicFilePath());
  int extrinsic_max_samples_param = static_cast<int>(extrinsic_max_samples_);
  ros_io_->param<int>("extrinsic_max_samples", extrinsic_max_samples_param, 400);
  extrinsic_max_samples_ = static_cast<size_t>(std::max(50, extrinsic_max_samples_param));
  ros_io_->param<bool>("enable_terminal_control", enable_terminal_control_, true);
  ros_io_->param<bool>("enable_csv_logging", enable_csv_logging_, true);
  ros_io_->param<bool>("enable_console_debug_logging", enable_console_debug_logging_, false);
  local_ip_manual_override_ = !local_ip_.empty();
  local_interface_static_ip_applied_ = false;
  local_interface_static_ip_.clear();
  if (!local_interface_static_ip_config_.empty() &&
      !isValidIpv4(local_interface_static_ip_config_)) {
    ROS_ERROR("[baton_mini_use_demo] local_interface_static_ip invalid: %s",
              local_interface_static_ip_config_.c_str());
    return false;
  }
  if (local_interface_static_prefix_len_ < 1 || local_interface_static_prefix_len_ > 32) {
    ROS_WARN("[baton_mini_use_demo] local_interface_static_prefix_len out of range (%d), clamp to %d",
             local_interface_static_prefix_len_,
             kLocalInterfaceStaticPrefixLen);
    local_interface_static_prefix_len_ = kLocalInterfaceStaticPrefixLen;
  }

  pose_tracker_.setPreferredSource(kPoseSourceWheelOdom);
  pose_tracker_.setSourceStaleTimeout(pose_stale_timeout_sec_);

  if (min_linear_command_distance_ < 0.0) {
    ROS_WARN("[baton_mini_use_demo] min_linear_command_distance < 0 (%.3f), clamp to 0.0",
             min_linear_command_distance_);
    min_linear_command_distance_ = 0.0;
  }
  if (short_move_tolerance_ratio_ < 0.0 || short_move_tolerance_ratio_ > 1.0) {
    ROS_WARN("[baton_mini_use_demo] short_move_tolerance_ratio out of [0,1] (%.3f), clamp",
             short_move_tolerance_ratio_);
    short_move_tolerance_ratio_ =
        std::max(0.0, std::min(1.0, short_move_tolerance_ratio_));
  }
  if (min_linear_completion_tolerance_ < 0.0) {
    ROS_WARN("[baton_mini_use_demo] min_linear_completion_tolerance < 0 (%.3f), clamp to 0.0",
             min_linear_completion_tolerance_);
    min_linear_completion_tolerance_ = 0.0;
  }
  if (linear_target_rebound_threshold_ < 0.0) {
    ROS_WARN("[baton_mini_use_demo] linear_target_rebound_threshold < 0 (%.3f), clamp to 0.0",
             linear_target_rebound_threshold_);
    linear_target_rebound_threshold_ = 0.0;
  }
  if (pose_stale_timeout_sec_ < 0.0) {
    ROS_WARN("[baton_mini_use_demo] pose_stale_timeout_sec < 0 (%.3f), clamp to 0.0",
             pose_stale_timeout_sec_);
    pose_stale_timeout_sec_ = 0.0;
  }
  pose_tracker_.setSourceStaleTimeout(pose_stale_timeout_sec_);
  if (linear_no_progress_timeout_sec_ < 0.0) {
    ROS_WARN("[baton_mini_use_demo] linear_no_progress_timeout_sec < 0 (%.3f), clamp to 0.0",
             linear_no_progress_timeout_sec_);
    linear_no_progress_timeout_sec_ = 0.0;
  }
  if (linear_reach_confirm_cycles_ < 1) {
    ROS_WARN("[baton_mini_use_demo] linear_reach_confirm_cycles < 1 (%d), clamp to 1",
             linear_reach_confirm_cycles_);
    linear_reach_confirm_cycles_ = 1;
  }
  if (extrinsic_save_interval_sec_ < 0.0) {
    extrinsic_save_interval_sec_ = 0.0;
  }
  if (extrinsic_translation_observable_rotation_deg_ < 0.0) {
    extrinsic_translation_observable_rotation_deg_ = 0.0;
  }
  if (extrinsic_translation_observable_travel_ < 0.0) {
    extrinsic_translation_observable_travel_ = 0.0;
  }
  if (control_extrinsic_activate_stable_cycles_ < extrinsic_stable_cycles_) {
    control_extrinsic_activate_stable_cycles_ = extrinsic_stable_cycles_;
  }
  if (control_extrinsic_replace_stable_cycles_ < control_extrinsic_activate_stable_cycles_) {
    control_extrinsic_replace_stable_cycles_ = control_extrinsic_activate_stable_cycles_;
  }
  if (control_extrinsic_replace_yaw_deg_ < 0.0) {
    control_extrinsic_replace_yaw_deg_ = 0.0;
  }
  if (control_extrinsic_replace_translation_ < 0.0) {
    control_extrinsic_replace_translation_ = 0.0;
  }
  if (prior_validation_min_travel_ < 0.0) {
    prior_validation_min_travel_ = 0.0;
  }
  if (prior_validation_yaw_deg_ < 0.0) {
    prior_validation_yaw_deg_ = 0.0;
  }
  if (prior_validation_translation_ < 0.0) {
    prior_validation_translation_ = 0.0;
  }
  if (prior_validation_residual_scale_ < 0.0) {
    prior_validation_residual_scale_ = 0.0;
  }
  if (wheel_odom_topic_.empty()) {
    ROS_ERROR("[baton_mini_use_demo] wheel_odom_topic is empty; online extrinsic calibration needs wheel odom");
    return false;
  }

  extrinsic_calibrator_.configure(extrinsic_max_samples_,
                                  extrinsic_solve_interval_sec_,
                                  extrinsic_match_time_tolerance_sec_,
                                  extrinsic_min_pair_translation_,
                                  extrinsic_min_pair_rotation_deg_,
                                  extrinsic_translation_observable_rotation_deg_,
                                  extrinsic_translation_observable_travel_,
                                  extrinsic_min_motion_pairs_,
                                  extrinsic_residual_threshold_,
                                  extrinsic_stable_yaw_deg_,
                                  extrinsic_stable_translation_,
                                  extrinsic_stable_cycles_,
                                  extrinsic_initial_yaw_deg_,
                                  extrinsic_initial_tx_,
                                  extrinsic_initial_ty_);

  ros_io_->initControlInterface(
      cmd_vel_topic_,
      odom_topic_,
      wheel_odom_topic_,
      std::bind(&BatonMiniSimpleController::onWheelOdom, this, std::placeholders::_1));

  if (local_ip_.empty()) {
    std::string detected_ip;
    bool detected_by_interface = false;
    bool static_ip_applied = false;
    if (!local_interface_.empty()) {
      if (!detectLocalIpByInterface(local_interface_, detected_ip)) {
        ROS_INFO("[baton_mini_use_demo] waiting up to %.1fs for interface %s IPv4 before route fallback",
                 kLocalInterfaceDetectWaitSec,
                 local_interface_.c_str());
      }
      detected_by_interface = detectLocalIpByInterfaceWithRetry(local_interface_,
                                                                kLocalInterfaceDetectWaitSec,
                                                                kLocalInterfaceDetectRetryIntervalSec,
                                                                detected_ip);
      if (!detected_by_interface) {
        const std::string static_ip = !local_interface_static_ip_config_.empty()
                                          ? local_interface_static_ip_config_
                                          : deriveStaticInterfaceIpv4(server_ip_);
        if (!static_ip.empty()) {
          ROS_WARN("[baton_mini_use_demo] interface %s has no IPv4 after %.1fs, try static local_ip %s/%d",
                   local_interface_.c_str(),
                   kLocalInterfaceDetectWaitSec,
                   static_ip.c_str(),
                   local_interface_static_prefix_len_);
          if (configureInterfaceIpv4(local_interface_, static_ip, local_interface_static_prefix_len_) &&
              detectLocalIpByInterfaceWithRetry(local_interface_,
                                                kLocalInterfaceStaticApplyWaitSec,
                                                kLocalInterfaceDetectRetryIntervalSec,
                                                detected_ip)) {
            detected_by_interface = true;
            static_ip_applied = true;
          } else {
            ROS_WARN("[baton_mini_use_demo] failed to apply static local_ip %s/%d on %s",
                     static_ip.c_str(),
                     local_interface_static_prefix_len_,
                     local_interface_.c_str());
          }
        }
      }
    }

    if (detected_by_interface) {
      local_ip_ = detected_ip;
      if (static_ip_applied) {
        local_interface_static_ip_applied_ = true;
        local_interface_static_ip_ = detected_ip;
        ROS_INFO("[baton_mini_use_demo] local_ip set on interface %s: %s",
                 local_interface_.c_str(),
                 local_ip_.c_str());
      } else {
        ROS_INFO("[baton_mini_use_demo] local_ip auto-detected by interface %s: %s",
                 local_interface_.c_str(),
                 local_ip_.c_str());
      }
    } else if (detectLocalIpByRoute(server_ip_, command_port_, detected_ip)) {
      local_ip_ = detected_ip;
      if (!local_interface_.empty()) {
        ROS_WARN("[baton_mini_use_demo] interface %s unavailable after %.1fs, fallback route local_ip: %s",
                 local_interface_.c_str(),
                 kLocalInterfaceDetectWaitSec,
                 local_ip_.c_str());
      } else {
        ROS_INFO("[baton_mini_use_demo] local_ip auto-detected by route: %s", local_ip_.c_str());
      }
    } else {
      ROS_ERROR("[baton_mini_use_demo] failed to auto-detect local_ip (if=%s server=%s)",
                local_interface_.empty() ? "<empty>" : local_interface_.c_str(),
                server_ip_.c_str());
      return false;
    }
  } else {
    if (!isValidIpv4(local_ip_)) {
      ROS_ERROR("[baton_mini_use_demo] local_ip invalid for manual override: %s",
                local_ip_.c_str());
      return false;
    }
    ROS_INFO("[baton_mini_use_demo] local_ip using manual config: %s", local_ip_.c_str());
  }

  std::string extrinsic_prior_err;
  if (extrinsic_calibrator_.loadPrior(extrinsic_file_path_, extrinsic_prior_err)) {
    const ExtrinsicCalibrationState state = extrinsic_calibrator_.state();
    loaded_prior_extrinsic_state_.available = true;
    loaded_prior_extrinsic_state_.validated_for_control = false;
    loaded_prior_extrinsic_state_.yaw_rad = state.yaw_rad;
    loaded_prior_extrinsic_state_.tx = state.tx;
    loaded_prior_extrinsic_state_.ty = state.ty;
    loaded_prior_extrinsic_state_.residual = state.residual;
    if (enable_console_debug_logging_) {
      ROS_INFO("[baton_mini_use_demo] loaded extrinsic prior: yaw=%.2fdeg tx=%.3f ty=%.3f from %s",
               state.yaw_rad * 180.0 / kPi,
               state.tx,
               state.ty,
               extrinsic_file_path_.c_str());
    }
  } else {
    loaded_prior_extrinsic_state_.available = false;
    loaded_prior_extrinsic_state_.validated_for_control = false;
    if (enable_console_debug_logging_) {
      ROS_WARN("[baton_mini_use_demo] extrinsic prior unavailable, start from initial guess yaw=%.2fdeg tx=%.3f ty=%.3f (%s)",
               extrinsic_initial_yaw_deg_,
               extrinsic_initial_tx_,
               extrinsic_initial_ty_,
               extrinsic_prior_err.c_str());
    }
  }

  if (enable_console_debug_logging_) {
    ROS_INFO("[baton_mini_use_demo] server_ip=%s local_ip=%s cmd_port=%d fast_odom=%s:%d linear=%.2fm/s angular=%.2frad/s min_linear_cmd=%.3f yaw_tol=%.2fdeg command_timeout=%.1fs ext_max_samples=%zu csv_log=%s ext_file=%s",
             server_ip_.c_str(),
             local_ip_.c_str(),
             command_port_,
             enable_fast_odom_tcp_ ? "ON" : "OFF",
             fast_odom_port_,
             linear_speed_,
             angular_speed_,
             min_linear_command_distance_,
             yaw_tolerance_deg_,
             command_timeout_sec_,
             extrinsic_max_samples_,
             enable_csv_logging_ ? "ON" : "OFF",
             extrinsic_file_path_.c_str());
  } else {
    ROS_INFO("[baton_mini_use_demo] server_ip=%s local_ip=%s cmd_port=%d fast_odom=%s:%d linear=%.2fm/s angular=%.2frad/s min_linear_cmd=%.3f yaw_tol=%.2fdeg command_timeout=%.1fs csv_log=%s",
             server_ip_.c_str(),
             local_ip_.c_str(),
             command_port_,
             enable_fast_odom_tcp_ ? "ON" : "OFF",
             fast_odom_port_,
             linear_speed_,
             angular_speed_,
             min_linear_command_distance_,
             yaw_tolerance_deg_,
             command_timeout_sec_,
             enable_csv_logging_ ? "ON" : "OFF");
  }

  if (!initCompareLogs()) {
    return false;
  }

  if (!initSdk()) {
    return false;
  }

  startTerminalInputThread();
  return true;
}

void BatonMiniSimpleController::run() {
  ROS_IO::LoopRate rate(control_rate_);
  while (ROS_IO::ok()) {
    controlStep();
    ROS_IO::spinOnce();
    rate.sleep();
  }
}

void vio_call BatonMiniSimpleController::connectCallback(int state, void* userData) {
  if (!userData) {
    return;
  }
  static_cast<BatonMiniSimpleController*>(userData)->onConnectState(state);
}

void vio_call BatonMiniSimpleController::eventCallback(const char* data, int length, void* userData) {
  if (!userData) {
    return;
  }
  static_cast<BatonMiniSimpleController*>(userData)->onEvent(data, length);
}

void vio_call BatonMiniSimpleController::streamCallback(
    int channel,
    const vio_frame_info_s* frameInfo,
    const char* frameData,
    void* userData) {
  if (!userData) {
    return;
  }
  static_cast<BatonMiniSimpleController*>(userData)->onStreamFrame(channel, frameInfo, frameData);
}

bool BatonMiniSimpleController::initSdk() {
  if (!net_vio_sdk_init()) {
    ROS_ERROR("[baton_mini_use_demo] net_vio_sdk_init failed");
    return false;
  }
  sdk_initialized_ = true;

  vio_login_info_s login_info;
  std::memset(&login_info, 0, sizeof(login_info));
  std::strncpy(login_info.ipaddr, server_ip_.c_str(), sizeof(login_info.ipaddr) - 1);
  login_info.port = command_port_;
  login_info.userData = this;
  login_info.connect_cb = &BatonMiniSimpleController::connectCallback;
  login_info.event_cb = &BatonMiniSimpleController::eventCallback;

  auto login_once = [this, &login_info]() -> bool {
    loginHandle = net_vio_login(login_info);
    if (!loginHandle) {
      return false;
    }
    logged_in_ = true;
    sdk_login_time_ = ROS_IO::nowSec();

    if (baton_client_ipaddress(local_ip_.c_str()) != 0) {
      ROS_WARN("[baton_mini_use_demo] set client ip failed, local_ip=%s", local_ip_.c_str());
    }
    return true;
  };

  loginHandle = nullptr;
  logged_in_ = false;
  if (!login_once()) {
    if (local_interface_static_ip_applied_ && !local_ip_manual_override_) {
      const std::string interface_local_ip = local_ip_;
      if (removeInterfaceIpv4(local_interface_,
                              local_interface_static_ip_,
                              local_interface_static_prefix_len_)) {
        ROS_WARN("[baton_mini_use_demo] static local_ip %s on %s still cannot login, remove it and retry route fallback",
                 local_interface_static_ip_.c_str(),
                 local_interface_.c_str());
      }
      local_interface_static_ip_applied_ = false;
      local_interface_static_ip_.clear();

      std::string route_ip;
      if (detectLocalIpByRoute(server_ip_, command_port_, route_ip) &&
          isValidIpv4(route_ip) && route_ip != interface_local_ip) {
        local_ip_ = route_ip;
        ROS_WARN("[baton_mini_use_demo] retry net_vio_login with fallback route local_ip: %s",
                 local_ip_.c_str());
        if (!login_once()) {
          ROS_ERROR("[baton_mini_use_demo] net_vio_login failed");
          shutdown();
          return false;
        }
      } else {
        ROS_ERROR("[baton_mini_use_demo] net_vio_login failed");
        shutdown();
        return false;
      }
    } else {
      ROS_ERROR("[baton_mini_use_demo] net_vio_login failed");
      shutdown();
      return false;
    }
  }

  if (print_device_status_) {
    get_device_version();
    printSmartStatus("init");
  }

  stream_handle_ = net_vio_stream_connect(loginHandle, kStreamChannel,
                                          &BatonMiniSimpleController::streamCallback);
  if (!stream_handle_) {
    ROS_ERROR("[baton_mini_use_demo] net_vio_stream_connect failed");
    shutdown();
    return false;
  }
  stream_connected_ = true;

  if (enable_fast_odom_tcp_) {
    tryEnableFastOdom();
    startFastOdomReceiver();
  }

  ROS_INFO("[baton_mini_use_demo] SDK login success and stream connected");
  return true;
}

void BatonMiniSimpleController::shutdown() {
  if (shutdown_done_.load()) {
    return;
  }
  shutdown_done_.store(true);

  publishCmdVel(0.0, 0.0);
  stopTerminalInputThread();

  if (logged_in_ && loginHandle) {
    const int state = system_state_.load();
    const bool state_rx = has_state_frame_.load();
    tryStopAlgorithm("shutdown", state, state_rx, true);
  }

  if (fast_odom_receiver_) {
    fast_odom_receiver_->stop();
    fast_odom_receiver_.reset();
  }

  if (stream_connected_ && stream_handle_) {
    net_vio_stream_disconnect(stream_handle_);
    stream_handle_ = nullptr;
    stream_connected_ = false;
  }

  if (logged_in_ && loginHandle) {
    if (enable_fast_odom_tcp_) {
      baton_open_fast_odom_recv(OFF);
    }
    net_vio_logout(loginHandle);
    loginHandle = nullptr;
    logged_in_ = false;
  }

  if (sdk_initialized_) {
    net_vio_sdk_exit();
    sdk_initialized_ = false;
  }

  maybeSaveExtrinsicPrior();
  closeCompareLogs();
  ROS_INFO("[baton_mini_use_demo] shutdown complete");
}

void BatonMiniSimpleController::onConnectState(int state) {
  switch (state) {
    case 1:
      break;
    case 0:
      ROS_WARN("[baton_mini_use_demo] SDK keepalive disconnected");
      break;
    case -1:
      ROS_ERROR("[baton_mini_use_demo] SDK keepalive connect error");
      break;
    case -2:
      ROS_WARN("[baton_mini_use_demo] SDK keepalive thread exit");
      break;
    default:
      break;
  }
}

void BatonMiniSimpleController::onEvent(const char* data, int length) {
  if (!data || length <= 0) {
    return;
  }
  const std::string msg(data, data + length);
  (void)msg;
}

void BatonMiniSimpleController::onStreamFrame(
    int channel, const vio_frame_info_s* frameInfo, const char* frameData) {
  if (channel != kStreamChannel || !frameInfo || !frameData) {
    return;
  }

  if (frameInfo->type == vio_frame_sys_state && frameInfo->length > 0) {
    const int new_state = static_cast<int>(
        static_cast<unsigned char>(frameData[frameInfo->length - 1]));
    const int old_state = system_state_.exchange(new_state);
    has_state_frame_.store(true);

    if (old_state != new_state) {
      ROS_INFO("[baton_mini_use_demo] system state changed: %s(%d) -> %s(%d)",
               systemStateName(old_state),
               old_state,
               systemStateName(new_state),
               new_state);
    }

    if (new_state == static_cast<int>(stereo3_initializing)) {
      if (old_state != static_cast<int>(stereo3_initializing) ||
          initializing_since_sec_.load() <= 0.0) {
        initializing_since_sec_.store(ROS_IO::nowSec());
      }
    } else {
      initializing_since_sec_.store(0.0);
    }

    if (new_state == static_cast<int>(ready)) {
      algorithm_start_sent_.store(false);
    }
    return;
  }

  if (frameInfo->type == vio_frame_pose_and_twist) {
    updatePoseFromStream(frameData, frameInfo->length);
  }
}

void BatonMiniSimpleController::onFastOdomPacket(const FastOdomPacket& odom) {
  got_fast_pose_.store(true);
  const double rx_time_sec = ROS_IO::nowSec();
  last_fast_raw_rx_sec_.store(rx_time_sec);

  PoseState state;
  state.px = odom.px;
  state.py = odom.py;
  state.pz = odom.pz;
  state.qx = odom.qx;
  state.qy = odom.qy;
  state.qz = odom.qz;
  state.qw = odom.qw;
  state.lx = odom.lx;
  state.ly = odom.ly;
  state.lz = odom.lz;
  state.ax = odom.ax;
  state.ay = odom.ay;
  state.az = odom.az;
  state.stamp_sec = (odom.t_s > 1.0) ? odom.t_s : rx_time_sec;

  onRawBatonPose(state, kPoseSourceFastOdomRaw, rx_time_sec);
}

void BatonMiniSimpleController::updatePoseFromStream(const char* frameData, unsigned int frameLen) {
  const size_t min_len = sizeof(StreamPosePacket) + sizeof(StreamSpeedPacket);
  if (frameLen < min_len) {
    ROS_WARN_THROTTLE(2.0, "[baton_mini_use_demo] pose_and_twist frame too short: %u", frameLen);
    return;
  }

  StreamPosePacket pose;
  StreamSpeedPacket speed;
  std::memset(&pose, 0, sizeof(pose));
  std::memset(&speed, 0, sizeof(speed));
  std::memcpy(&pose, frameData, sizeof(pose));
  std::memcpy(&speed, frameData + sizeof(pose), sizeof(speed));

  got_stream_pose_.store(true);
  const double rx_time_sec = ROS_IO::nowSec();
  last_stream_raw_rx_sec_.store(rx_time_sec);

  PoseState state;
  state.px = pose.px;
  state.py = pose.py;
  state.pz = pose.pz;
  state.qx = pose.qx;
  state.qy = pose.qy;
  state.qz = pose.qz;
  state.qw = pose.qw;
  state.lx = speed.lx;
  state.ly = speed.ly;
  state.lz = speed.lz;
  state.ax = speed.ax;
  state.ay = speed.ay;
  state.az = speed.az;
  state.stamp_sec = rx_time_sec;

  onRawBatonPose(state, kPoseSourceStreamRaw, rx_time_sec);
}

void BatonMiniSimpleController::onRawBatonPose(
    const PoseState& pose, int pose_source, double rx_time_sec) {
  if (!isPoseReasonable(pose)) {
    ROS_WARN_THROTTLE(2.0,
                      "[baton_mini_use_demo] ignore invalid pose sample from %s",
                      poseSourceName(pose_source));
    return;
  }

  if (!shouldUseBatonRawSource(pose_source, rx_time_sec)) {
    return;
  }

  if (shouldCollectCalibrationSamples(rx_time_sec)) {
    extrinsic_calibrator_.addBatonSample(pose, rx_time_sec);
  }
  const ExtrinsicCalibrationState calibration_state = extrinsic_calibrator_.state();
  maybePromoteControlExtrinsic(calibration_state, "baton_pose");

  PoseState baton_base_pose;
  const bool has_baton_base_pose = transformRawBatonToControlBase(pose, baton_base_pose);
  logBatonPoseSample(pose,
                     pose_source,
                     has_baton_base_pose ? &baton_base_pose : nullptr,
                     calibration_state);
  logCalibrationTrace(calibration_state);

  if (has_baton_base_pose) {
    updateControlPose(baton_base_pose, kPoseSourceBatonBase);
  }
}

void BatonMiniSimpleController::updateControlPose(const PoseState& pose, int pose_source) {
  const PoseUpdateInfo info = pose_tracker_.update(pose, pose_source);
  if (!info.accepted) {
    return;
  }

  if (info.first_control_pose) {
    ROS_INFO("[baton_mini_use_demo] control pose ready from %s", poseSourceName(info.control_source));
  } else if (info.switched_control_source) {
    ROS_INFO("[baton_mini_use_demo] control pose source switched to %s",
             poseSourceName(info.control_source));
  }

  publishOdom(pose);
}

bool BatonMiniSimpleController::tryStopAlgorithm(
    const char* reason, int state, bool has_state_frame, bool force_if_unknown) {
  const double now_sec = ROS_IO::nowSec();
  if (last_stop_try_time_ > 0.0 && (now_sec - last_stop_try_time_) < 1.0) {
    return false;
  }

  if (!has_state_frame) {
    if (!force_if_unknown) {
      ROS_WARN_THROTTLE(2.0,
                        "[baton_mini_use_demo] skip algorithm stop (reason=%s): state unknown",
                        reason ? reason : "unknown");
      return false;
    }
    ROS_WARN("[baton_mini_use_demo] state unknown, force trying algorithm stop (reason=%s)",
             reason ? reason : "unknown");
  } else if (!isAlgorithmActiveState(state)) {
    return false;
  }

  last_stop_try_time_ = now_sec;
  const bool ok = algo_stop();
  if (ok) {
    algorithm_start_sent_.store(false);
    ROS_INFO("[baton_mini_use_demo] algorithm stop command sent (reason=%s)",
             reason ? reason : "unknown");
  } else {
    ROS_WARN("[baton_mini_use_demo] failed to send algorithm stop command (reason=%s)",
             reason ? reason : "unknown");
  }
  return ok;
}

bool BatonMiniSimpleController::tryStartAlgorithm(const char* reason, int state, bool has_state_frame) {
  if (!has_state_frame) {
    ROS_WARN_THROTTLE(2.0,
                      "[baton_mini_use_demo] skip algorithm start (reason=%s): state unknown",
                      reason ? reason : "unknown");
    return false;
  }

  if (isAlgorithmActiveState(state)) {
    return tryStopAlgorithm("pre_start_stop", state, has_state_frame, false);
  }

  if (state != static_cast<int>(ready)) {
    ROS_WARN_THROTTLE(2.0,
                      "[baton_mini_use_demo] skip algorithm start (reason=%s): state=%s(%d), expect ready(%d)",
                      reason ? reason : "unknown",
                      systemStateName(state),
                      state,
                      static_cast<int>(ready));
    return false;
  }

  const double now_sec = ROS_IO::nowSec();
  if (last_start_try_time_ > 0.0 && (now_sec - last_start_try_time_) < 1.0) {
    return false;
  }
  last_start_try_time_ = now_sec;

  const bool ok = alog_start();
  if (ok) {
    algorithm_start_sent_.store(true);
    ROS_INFO("[baton_mini_use_demo] algorithm start command sent (reason=%s)",
             reason ? reason : "unknown");
  } else {
    ROS_WARN("[baton_mini_use_demo] failed to send algorithm start command (reason=%s)",
             reason ? reason : "unknown");
  }
  return ok;
}

void BatonMiniSimpleController::maybeRestartWhenInitializingStuck(int state) {
  if (!enable_auto_algo_restart_) {
    return;
  }
  if (state != static_cast<int>(stereo3_initializing)) {
    return;
  }
  double initializing_since_sec = initializing_since_sec_.load();
  if (initializing_since_sec <= 0.0) {
    initializing_since_sec = ROS_IO::nowSec();
    initializing_since_sec_.store(initializing_since_sec);
  }

  const double now_sec = ROS_IO::nowSec();
  const double stuck_sec = now_sec - initializing_since_sec;
  if (stuck_sec < 0.0) {
    initializing_since_sec_.store(now_sec);
    return;
  }
  if (stuck_sec < initializing_stuck_timeout_) {
    return;
  }

  if (max_init_restart_times_ >= 0 && algo_restart_count_ >= max_init_restart_times_) {
    ROS_ERROR_THROTTLE(5.0,
                       "[baton_mini_use_demo] initializing stuck %.1fs, restart limit reached (%d)",
                       stuck_sec,
                       max_init_restart_times_);
    return;
  }

  if (last_algo_restart_time_ > 0.0 &&
      (now_sec - last_algo_restart_time_) < restart_cooldown_) {
    return;
  }

  const bool ok = algo_restart();
  last_algo_restart_time_ = now_sec;
  if (ok) {
    ++algo_restart_count_;
    algorithm_start_sent_.store(false);
    ROS_WARN("[baton_mini_use_demo] state stuck in initializing for %.1fs, auto algo_restart sent (count=%d)",
             stuck_sec,
             algo_restart_count_);
  } else {
    ROS_ERROR("[baton_mini_use_demo] failed to send auto algo_restart after %.1fs stuck", stuck_sec);
  }
}

void BatonMiniSimpleController::maybePrintRuntimeStatus() {
  if (!print_device_status_) {
    return;
  }

  const double now_sec = ROS_IO::nowSec();
  if (last_smart_status_log_time_ > 0.0 &&
      (now_sec - last_smart_status_log_time_) < smart_status_log_period_) {
    return;
  }
  last_smart_status_log_time_ = now_sec;
  printSmartStatus("runtime");
}

bool BatonMiniSimpleController::shouldUseBatonRawSource(int pose_source, double rx_time_sec) const {
  if (pose_source == kPoseSourceFastOdomRaw) {
    return enable_fast_odom_tcp_;
  }
  if (pose_source != kPoseSourceStreamRaw) {
    return false;
  }
  if (!enable_fast_odom_tcp_) {
    return true;
  }

  const double fast_rx_sec = last_fast_raw_rx_sec_.load();
  if (fast_rx_sec <= 0.0) {
    return true;
  }

  const double fast_timeout = pose_stale_timeout_sec_ > 0.0 ? pose_stale_timeout_sec_ : 0.5;
  return (rx_time_sec - fast_rx_sec) > fast_timeout;
}

bool BatonMiniSimpleController::shouldCollectCalibrationSamples(double rx_time_sec) const {
  if (!calibration_collecting_enabled_.load()) {
    return false;
  }

  const double last_motion_sec = last_calibration_motion_rx_sec_.load();
  if (last_motion_sec <= 0.0) {
    return false;
  }
  return (rx_time_sec - last_motion_sec) <= kCalibrationMotionHoldSec;
}

bool BatonMiniSimpleController::hasActiveControlExtrinsic() const {
  std::lock_guard<std::mutex> lock(control_extrinsic_mutex_);
  return control_extrinsic_state_.active;
}

bool BatonMiniSimpleController::getControlExtrinsicState(ControlExtrinsicState& state) const {
  std::lock_guard<std::mutex> lock(control_extrinsic_mutex_);
  if (!control_extrinsic_state_.active) {
    return false;
  }
  state = control_extrinsic_state_;
  return true;
}

bool BatonMiniSimpleController::transformRawBatonToControlBase(const PoseState& raw_pose,
                                                               PoseState& base_pose) const {
  ControlExtrinsicState state;
  if (!getControlExtrinsicState(state)) {
    return false;
  }

  base_pose = raw_pose;
  const double sensor_yaw = rawYawFromPose(raw_pose);

  double sensor_to_base_tx = 0.0;
  double sensor_to_base_ty = 0.0;
  inverseRotate2D(state.yaw_rad,
                  -state.tx,
                  -state.ty,
                  sensor_to_base_tx,
                  sensor_to_base_ty);

  double world_offset_x = 0.0;
  double world_offset_y = 0.0;
  rotate2D(sensor_yaw, sensor_to_base_tx, sensor_to_base_ty, world_offset_x, world_offset_y);

  base_pose.px = raw_pose.px + world_offset_x;
  base_pose.py = raw_pose.py + world_offset_y;
  base_pose.pz = raw_pose.pz;

  const double base_yaw = normalizeAngleRad(sensor_yaw - state.yaw_rad);
  base_pose.qx = 0.0;
  base_pose.qy = 0.0;
  base_pose.qz = std::sin(base_yaw * 0.5);
  base_pose.qw = std::cos(base_yaw * 0.5);
  return true;
}

void BatonMiniSimpleController::maybeActivateValidatedPrior(
    const ExtrinsicCalibrationState& calibration_state,
    const char* reason,
    double validation_travel_hint) {
  if (command_plan_executor_.hasActiveCommand() || !loaded_prior_extrinsic_state_.available ||
      loaded_prior_extrinsic_state_.validated_for_control || hasActiveControlExtrinsic()) {
    return;
  }
  if (!calibration_state.prior_loaded || calibration_state.motion_pairs < extrinsic_min_motion_pairs_) {
    return;
  }

  const double effective_validation_travel =
      std::max(calibration_state.travel_distance, std::max(0.0, validation_travel_hint));
  const bool informative_motion = effective_validation_travel >= prior_validation_min_travel_;
  if (!informative_motion) {
    return;
  }

  const double yaw_delta_deg =
      std::fabs(normalizeAngleRad(calibration_state.yaw_rad - loaded_prior_extrinsic_state_.yaw_rad)) *
      180.0 / kPi;
  const double tx_delta = std::fabs(calibration_state.tx - loaded_prior_extrinsic_state_.tx);
  const double ty_delta = std::fabs(calibration_state.ty - loaded_prior_extrinsic_state_.ty);
  const double residual_limit =
      std::max(extrinsic_residual_threshold_,
               std::max(1e-4, loaded_prior_extrinsic_state_.residual)) *
      std::max(1.0, prior_validation_residual_scale_);

  if (yaw_delta_deg > prior_validation_yaw_deg_ || tx_delta > prior_validation_translation_ ||
      ty_delta > prior_validation_translation_ || calibration_state.residual > residual_limit) {
    return;
  }

  ControlExtrinsicState snapshot;
  {
    std::lock_guard<std::mutex> lock(control_extrinsic_mutex_);
    if (control_extrinsic_state_.active) {
      return;
    }
    control_extrinsic_state_.active = true;
    control_extrinsic_state_.dirty = false;
    control_extrinsic_state_.yaw_rad = loaded_prior_extrinsic_state_.yaw_rad;
    control_extrinsic_state_.tx = loaded_prior_extrinsic_state_.tx;
    control_extrinsic_state_.ty = loaded_prior_extrinsic_state_.ty;
    control_extrinsic_state_.residual = calibration_state.residual;
    control_extrinsic_state_.activated_time = ROS_IO::nowSec();
    snapshot = control_extrinsic_state_;
  }

  loaded_prior_extrinsic_state_.validated_for_control = true;
  if (enable_console_debug_logging_) {
    ROS_INFO("[baton_mini_use_demo] control extrinsic activated from validated prior (%s): yaw=%.2fdeg tx=%.3f ty=%.3f residual=%.4f candidate_delta(yaw=%.2fdeg tx=%.3f ty=%.3f) travel=%.3fm rot=%.1fdeg",
             reason ? reason : "unknown",
             snapshot.yaw_rad * 180.0 / kPi,
             snapshot.tx,
             snapshot.ty,
             snapshot.residual,
             yaw_delta_deg,
             tx_delta,
             ty_delta,
             effective_validation_travel,
             calibration_state.total_rotation_deg);
  }
}

void BatonMiniSimpleController::maybePromoteControlExtrinsic(
    const ExtrinsicCalibrationState& calibration_state, const char* reason) {
  if (!calibration_state.converged || command_plan_executor_.hasActiveCommand()) {
    return;
  }

  const double candidate_yaw = calibration_state.yaw_rad;
  const double candidate_tx = calibration_state.tx;
  const double candidate_ty = calibration_state.ty;
  const double candidate_residual = calibration_state.residual;

  bool activated = false;
  bool replaced = false;
  ControlExtrinsicState snapshot;
  double yaw_delta_deg = 0.0;
  double tx_delta = 0.0;
  double ty_delta = 0.0;

  {
    std::lock_guard<std::mutex> lock(control_extrinsic_mutex_);
    if (!control_extrinsic_state_.active) {
      if (calibration_state.stable_cycles < control_extrinsic_activate_stable_cycles_) {
        return;
      }
      control_extrinsic_state_.active = true;
      control_extrinsic_state_.dirty = true;
      control_extrinsic_state_.yaw_rad = candidate_yaw;
      control_extrinsic_state_.tx = candidate_tx;
      control_extrinsic_state_.ty = candidate_ty;
      control_extrinsic_state_.residual = candidate_residual;
      control_extrinsic_state_.activated_time = ROS_IO::nowSec();
      activated = true;
    } else {
      if (calibration_state.stable_cycles < control_extrinsic_replace_stable_cycles_) {
        return;
      }
      yaw_delta_deg = std::fabs(normalizeAngleRad(candidate_yaw - control_extrinsic_state_.yaw_rad)) *
                      180.0 / kPi;
      tx_delta = std::fabs(candidate_tx - control_extrinsic_state_.tx);
      ty_delta = std::fabs(candidate_ty - control_extrinsic_state_.ty);
      if (yaw_delta_deg <= control_extrinsic_replace_yaw_deg_ &&
          tx_delta <= control_extrinsic_replace_translation_ &&
          ty_delta <= control_extrinsic_replace_translation_) {
        return;
      }

      control_extrinsic_state_.dirty = true;
      control_extrinsic_state_.yaw_rad = candidate_yaw;
      control_extrinsic_state_.tx = candidate_tx;
      control_extrinsic_state_.ty = candidate_ty;
      control_extrinsic_state_.residual = candidate_residual;
      control_extrinsic_state_.activated_time = ROS_IO::nowSec();
      replaced = true;
    }
    snapshot = control_extrinsic_state_;
  }

  if (activated) {
    if (enable_console_debug_logging_) {
      ROS_INFO("[baton_mini_use_demo] control extrinsic activated (%s): yaw=%.2fdeg tx=%.3f ty=%.3f residual=%.4f stable_cycles=%d",
               reason ? reason : "unknown",
               snapshot.yaw_rad * 180.0 / kPi,
               snapshot.tx,
               snapshot.ty,
               snapshot.residual,
               calibration_state.stable_cycles);
    }
  } else if (replaced) {
    if (enable_console_debug_logging_) {
      ROS_INFO("[baton_mini_use_demo] control extrinsic replaced (%s): yaw=%.2fdeg tx=%.3f ty=%.3f residual=%.4f delta_yaw=%.2fdeg delta_tx=%.3f delta_ty=%.3f stable_cycles=%d",
               reason ? reason : "unknown",
               snapshot.yaw_rad * 180.0 / kPi,
               snapshot.tx,
               snapshot.ty,
               snapshot.residual,
               yaw_delta_deg,
               tx_delta,
               ty_delta,
               calibration_state.stable_cycles);
    }
  }
}

void BatonMiniSimpleController::refreshPreferredControlSource(double prior_validation_travel_hint) {
  const ExtrinsicCalibrationState state = extrinsic_calibrator_.state();
  maybeActivateValidatedPrior(state, "refresh", prior_validation_travel_hint);
  maybePromoteControlExtrinsic(state, "refresh");
  const bool use_visual_control = hasActiveControlExtrinsic();
  pose_tracker_.setPreferredSource(use_visual_control ? kPoseSourceBatonBase : kPoseSourceWheelOdom);

  if (use_visual_control == using_visual_control_) {
    return;
  }

  using_visual_control_ = use_visual_control;
  if (using_visual_control_) {
    ControlExtrinsicState control_state;
    if (getControlExtrinsicState(control_state)) {
      if (enable_console_debug_logging_) {
        ROS_INFO("[baton_mini_use_demo] switch control to baton_base using frozen extrinsic: yaw=%.2fdeg tx=%.3f ty=%.3f residual=%.4f",
                 control_state.yaw_rad * 180.0 / kPi,
                 control_state.tx,
                 control_state.ty,
                 control_state.residual);
      }
    } else if (enable_console_debug_logging_) {
      ROS_INFO("[baton_mini_use_demo] switch control to baton_base");
    }
  } else if (enable_console_debug_logging_) {
    ROS_INFO("[baton_mini_use_demo] control uses wheel odom until frozen Baton extrinsic is ready");
  }
}

void BatonMiniSimpleController::logCalibrationSummary(uint64_t command_seq, const char* reason) {
  const ExtrinsicCalibrationState state = extrinsic_calibrator_.state();
  ControlExtrinsicState control_state;
  const bool has_control_state = getControlExtrinsicState(control_state);
  if (!enable_console_debug_logging_) {
    return;
  }
  if (has_control_state) {
    ROS_INFO("[baton_mini_use_demo] calibration after command #%llu (%s): candidate=%s matched=%d motions=%d travel=%.3fm rot=%.1fdeg yaw=%.2fdeg tx=%.3f ty=%.3f residual=%.4f | control yaw=%.2fdeg tx=%.3f ty=%.3f residual=%.4f",
             static_cast<unsigned long long>(command_seq),
             reason ? reason : "unknown",
             state.converged ? "converged" : "not_converged",
             state.matched_samples,
             state.motion_pairs,
             state.travel_distance,
             state.total_rotation_deg,
             state.yaw_rad * 180.0 / kPi,
             state.tx,
             state.ty,
             state.residual,
             control_state.yaw_rad * 180.0 / kPi,
             control_state.tx,
             control_state.ty,
             control_state.residual);
    return;
  }

  ROS_INFO("[baton_mini_use_demo] calibration after command #%llu (%s): %s matched=%d motions=%d travel=%.3fm rot=%.1fdeg yaw=%.2fdeg tx=%.3f ty=%.3f residual=%.4f",
           static_cast<unsigned long long>(command_seq),
           reason ? reason : "unknown",
           state.converged ? "converged" : "not_converged",
           state.matched_samples,
           state.motion_pairs,
           state.travel_distance,
           state.total_rotation_deg,
           state.yaw_rad * 180.0 / kPi,
           state.tx,
           state.ty,
           state.residual);
}

void BatonMiniSimpleController::maybeSaveExtrinsicPrior() {
  ControlExtrinsicState control_state;
  if (!getControlExtrinsicState(control_state) || !control_state.dirty) {
    return;
  }
  const double now_sec = ROS_IO::nowSec();
  if (last_extrinsic_save_time_ > 0.0 &&
      (now_sec - last_extrinsic_save_time_) < extrinsic_save_interval_sec_) {
    return;
  }

  const std::string parent_dir = parentDirectory(extrinsic_file_path_);
  if (!parent_dir.empty() && !ensureDirectoryExists(parent_dir)) {
    ROS_WARN("[baton_mini_use_demo] failed to create extrinsic prior dir: %s", parent_dir.c_str());
    return;
  }

  std::ofstream output(extrinsic_file_path_.c_str(), std::ios::out | std::ios::trunc);
  if (!output.is_open()) {
    ROS_WARN("[baton_mini_use_demo] failed to save extrinsic prior to %s: open failed",
             extrinsic_file_path_.c_str());
    return;
  }
  output.setf(std::ios::fixed);
  output.precision(9);
  output << "# baton_mini_use_demo planar extrinsic prior\n";
  output << "version 2\n";
  output << "yaw_rad " << control_state.yaw_rad << '\n';
  output << "tx " << control_state.tx << '\n';
  output << "ty " << control_state.ty << '\n';
  output << "residual " << control_state.residual << '\n';
  output << "saved_at " << now_sec << '\n';
  if (!output.good()) {
    ROS_WARN("[baton_mini_use_demo] failed to save extrinsic prior to %s: write failed",
             extrinsic_file_path_.c_str());
    return;
  }
  output.close();

  {
    std::lock_guard<std::mutex> lock(control_extrinsic_mutex_);
    if (control_extrinsic_state_.active &&
        control_extrinsic_state_.activated_time == control_state.activated_time &&
        std::fabs(control_extrinsic_state_.yaw_rad - control_state.yaw_rad) < 1e-9 &&
        std::fabs(control_extrinsic_state_.tx - control_state.tx) < 1e-9 &&
        std::fabs(control_extrinsic_state_.ty - control_state.ty) < 1e-9) {
      control_extrinsic_state_.dirty = false;
    }
  }
  last_extrinsic_save_time_ = now_sec;
  if (enable_console_debug_logging_) {
    ROS_INFO("[baton_mini_use_demo] saved extrinsic prior to %s", extrinsic_file_path_.c_str());
  }
}

void BatonMiniSimpleController::tryEnableFastOdom() {
  if (!enable_fast_odom_tcp_ || got_fast_pose_.load()) {
    return;
  }

  const double now_sec = ROS_IO::nowSec();
  if (last_fast_odom_switch_try_time_ > 0.0 &&
      (now_sec - last_fast_odom_switch_try_time_) < fast_odom_switch_retry_interval_) {
    return;
  }
  last_fast_odom_switch_try_time_ = now_sec;

  const int ret = baton_open_fast_odom_recv(ON);
  fast_odom_switch_on_ = (ret == 0);
  if (fast_odom_switch_on_) {
    ROS_INFO("[baton_mini_use_demo] fast odom ON request sent");
  } else {
    ROS_WARN_THROTTLE(10.0, "[baton_mini_use_demo] failed to request fast odom ON");
  }
}

void BatonMiniSimpleController::startFastOdomReceiver() {
  if (!enable_fast_odom_tcp_ || fast_odom_receiver_) {
    return;
  }

  fast_odom_receiver_.reset(new FastOdomTcpReceiver(
      server_ip_, fast_odom_port_, [this](const FastOdomPacket& odom) {
        this->onFastOdomPacket(odom);
      }));
  fast_odom_receiver_->start();
}

void BatonMiniSimpleController::printSmartStatus(const char* tag) {
  if (!logged_in_ || !loginHandle) {
    return;
  }

  char buffer[cfg_max];
  std::memset(buffer, 0, sizeof(buffer));
  if (net_vio_get_cfg(loginHandle, ctrl_smart_status, buffer, cfg_max)) {
    ROS_INFO("[baton_mini_use_demo][%s] smart cfg: %s", tag, buffer);
  } else {
    ROS_WARN("[baton_mini_use_demo][%s] get smart cfg failed", tag);
  }
}

bool BatonMiniSimpleController::initCompareLogs() {
  if (!enable_csv_logging_) {
    return true;
  }

  if (log_root_dir_.empty()) {
    log_root_dir_ = defaultLogRootDir();
  }
  if (!ensureDirectoryExists(log_root_dir_)) {
    ROS_ERROR("[baton_mini_use_demo] failed to create log_root_dir: %s", log_root_dir_.c_str());
    return false;
  }

  log_session_dir_ = log_root_dir_;
  if (!log_session_dir_.empty() && log_session_dir_[log_session_dir_.size() - 1] != '/') {
    log_session_dir_ += "/";
  }
  log_session_dir_ += makeLogSessionName();

  if (!ensureDirectoryExists(log_session_dir_)) {
    ROS_ERROR("[baton_mini_use_demo] failed to create log session dir: %s",
              log_session_dir_.c_str());
    return false;
  }

  const std::string baton_pose_path = log_session_dir_ + "/baton_pose.csv";
  const std::string wheel_odom_path = log_session_dir_ + "/wheel_odom.csv";
  const std::string control_trace_path = log_session_dir_ + "/control_trace.csv";
  const std::string cmd_vel_path = log_session_dir_ + "/cmd_vel.csv";
  const std::string calibration_trace_path = log_session_dir_ + "/calibration_trace.csv";

  std::string err_msg;
  if (!async_file_logger_.open(
          AsyncFileLogger::kChannelBatonPose,
          baton_pose_path,
          "rx_stamp,device_stamp,raw_source,px,py,pz,raw_yaw,lx,ly,lz,ax,ay,az,"
          "base_px,base_py,base_yaw,ext_yaw,ext_tx,ext_ty,ext_residual,ext_converged,"
          "control_ext_yaw,control_ext_tx,control_ext_ty,control_ext_active",
          err_msg) ||
      !async_file_logger_.open(AsyncFileLogger::kChannelWheelOdom,
                               wheel_odom_path,
                               "stamp,topic,px,py,pz,yaw,vx,vy,vz,wx,wy,wz",
                               err_msg) ||
      !async_file_logger_.open(
          AsyncFileLogger::kChannelCmdVel, cmd_vel_path, "stamp,vx,wz", err_msg) ||
      !async_file_logger_.open(
          AsyncFileLogger::kChannelCalibrationTrace,
          calibration_trace_path,
          "stamp,matched_samples,motion_pairs,travel_distance,total_rotation_deg,"
          "yaw_rad,tx,ty,residual,stable_cycles,converged,prior_loaded",
          err_msg)) {
    ROS_ERROR("[baton_mini_use_demo] failed to open async log files in %s: %s",
              log_session_dir_.c_str(),
              err_msg.c_str());
    closeCompareLogs();
    return false;
  }
  if (!async_file_logger_.open(
          AsyncFileLogger::kChannelControlTrace,
          control_trace_path,
          "stamp,seq,step_index,step_total,command,command_value,pose_source,px,py,raw_yaw,control_yaw,target_x,target_y,desired_yaw,"
          "yaw_err,distance_to_target,along_progress,cross_track_error,completion_tolerance,"
          "vx_cmd,wz_cmd,mode",
          err_msg)) {
    ROS_ERROR("[baton_mini_use_demo] failed to open control trace log: %s (%s)",
              control_trace_path.c_str(),
              err_msg.c_str());
    closeCompareLogs();
    return false;
  }

  async_file_logger_.start();

  ROS_INFO("[baton_mini_use_demo] compare logs enabled: %s", log_session_dir_.c_str());
  return true;
}

void BatonMiniSimpleController::closeCompareLogs() {
  async_file_logger_.stop();
  std::lock_guard<std::mutex> lock(log_state_mutex_);
  last_calibration_trace_log_time_ = 0.0;
  last_baton_pose_log_time_ = 0.0;
  last_wheel_odom_log_time_ = 0.0;
}

void BatonMiniSimpleController::onWheelOdom(OdomConstPtrRef msg) {
  if (!msg) {
    return;
  }

  const double rx_time_sec = ROS_IO::nowSec();
  double stamp_sec = ROS_IO::stampToSec(msg->header.stamp);
  if (ROS_IO::isZeroStampSec(stamp_sec)) {
    stamp_sec = rx_time_sec;
  }

  bool should_log_wheel = false;
  if (enable_csv_logging_) {
    std::lock_guard<std::mutex> lock(log_state_mutex_);
    should_log_wheel =
        async_file_logger_.isOpen(AsyncFileLogger::kChannelWheelOdom) &&
        (last_wheel_odom_log_time_ <= 0.0 ||
         (rx_time_sec - last_wheel_odom_log_time_) >= kWheelOdomLogIntervalSec);
    if (should_log_wheel) {
      last_wheel_odom_log_time_ = rx_time_sec;
    }
  }
  if (should_log_wheel) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(9)
        << stamp_sec << ','
        << wheel_odom_topic_ << ','
        << msg->pose.pose.position.x << ','
        << msg->pose.pose.position.y << ','
        << msg->pose.pose.position.z << ','
        << msgYawFromOdom(*msg) << ','
        << msg->twist.twist.linear.x << ','
        << msg->twist.twist.linear.y << ','
        << msg->twist.twist.linear.z << ','
        << msg->twist.twist.angular.x << ','
        << msg->twist.twist.angular.y << ','
        << msg->twist.twist.angular.z << '\n';
    async_file_logger_.enqueue(AsyncFileLogger::kChannelWheelOdom, oss.str());
  }

  PoseState pose;
  pose.px = msg->pose.pose.position.x;
  pose.py = msg->pose.pose.position.y;
  pose.pz = msg->pose.pose.position.z;
  pose.qx = msg->pose.pose.orientation.x;
  pose.qy = msg->pose.pose.orientation.y;
  pose.qz = msg->pose.pose.orientation.z;
  pose.qw = msg->pose.pose.orientation.w;
  pose.lx = msg->twist.twist.linear.x;
  pose.ly = msg->twist.twist.linear.y;
  pose.lz = msg->twist.twist.linear.z;
  pose.ax = msg->twist.twist.angular.x;
  pose.ay = msg->twist.twist.angular.y;
  pose.az = msg->twist.twist.angular.z;
  pose.stamp_sec = stamp_sec;

  const bool command_active = command_plan_executor_.hasActiveCommand();
  const double linear_speed = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
  const double angular_speed = std::fabs(msg->twist.twist.angular.z);
  const bool wheel_moving =
      linear_speed >= kCalibrationLinearMotionMin || angular_speed >= kCalibrationAngularMotionMin;

  bool collect_now = false;
  if (command_active) {
    if (wheel_moving) {
      last_calibration_motion_rx_sec_.store(rx_time_sec);
      collect_now = true;
    } else {
      const double last_motion_sec = last_calibration_motion_rx_sec_.load();
      if (last_motion_sec > 0.0 &&
          (rx_time_sec - last_motion_sec) <= kCalibrationMotionHoldSec) {
        collect_now = true;
      }
    }
  }
  calibration_collecting_enabled_.store(collect_now);

  if (collect_now) {
    extrinsic_calibrator_.addWheelSample(pose, rx_time_sec);
  }
  updateControlPose(pose, kPoseSourceWheelOdom);
}

double BatonMiniSimpleController::rawYawFromPose(const PoseState& pose) const {
  return yawFromQuaternion(pose.qx, pose.qy, pose.qz, pose.qw);
}

double BatonMiniSimpleController::controlYawFromPose(const PoseState& pose) const {
  return rawYawFromPose(pose);
}

void BatonMiniSimpleController::logBatonPoseSample(const PoseState& raw_pose,
                                                   int pose_source,
                                                   const PoseState* baton_base_pose,
                                                   const ExtrinsicCalibrationState& calibration_state) {
  if (!enable_csv_logging_) {
    return;
  }

  const double now_sec = ROS_IO::nowSec();
  {
    std::lock_guard<std::mutex> lock(log_state_mutex_);
    if (!async_file_logger_.isOpen(AsyncFileLogger::kChannelBatonPose)) {
      return;
    }
    if (last_baton_pose_log_time_ > 0.0 &&
        (now_sec - last_baton_pose_log_time_) < kBatonPoseLogIntervalSec) {
      return;
    }
    last_baton_pose_log_time_ = now_sec;
  }

  ControlExtrinsicState control_state;
  const bool has_control_state = getControlExtrinsicState(control_state);
  const bool has_baton_base_pose = (baton_base_pose != nullptr);
  const double baton_base_px = has_baton_base_pose ? baton_base_pose->px : 0.0;
  const double baton_base_py = has_baton_base_pose ? baton_base_pose->py : 0.0;
  const double baton_base_yaw = has_baton_base_pose ? rawYawFromPose(*baton_base_pose) : 0.0;

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(9)
      << now_sec << ','
      << raw_pose.stamp_sec << ','
      << poseSourceName(pose_source) << ','
      << raw_pose.px << ','
      << raw_pose.py << ','
      << raw_pose.pz << ','
      << rawYawFromPose(raw_pose) << ','
      << raw_pose.lx << ','
      << raw_pose.ly << ','
      << raw_pose.lz << ','
      << raw_pose.ax << ','
      << raw_pose.ay << ','
      << raw_pose.az << ',';
  appendOptionalCsvDouble(oss, has_baton_base_pose, baton_base_px);
  oss << ',';
  appendOptionalCsvDouble(oss, has_baton_base_pose, baton_base_py);
  oss << ',';
  appendOptionalCsvDouble(oss, has_baton_base_pose, baton_base_yaw);
  oss << ','
      << calibration_state.yaw_rad << ','
      << calibration_state.tx << ','
      << calibration_state.ty << ','
      << calibration_state.residual << ','
      << (calibration_state.converged ? 1 : 0) << ',';
  appendOptionalCsvDouble(oss, has_control_state, control_state.yaw_rad);
  oss << ',';
  appendOptionalCsvDouble(oss, has_control_state, control_state.tx);
  oss << ',';
  appendOptionalCsvDouble(oss, has_control_state, control_state.ty);
  oss << ','
      << (has_control_state ? 1 : 0) << '\n';
  async_file_logger_.enqueue(AsyncFileLogger::kChannelBatonPose, oss.str());
}

void BatonMiniSimpleController::logCalibrationTrace(
    const ExtrinsicCalibrationState& calibration_state) {
  if (!enable_csv_logging_) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(log_state_mutex_);
    if (calibration_state.last_update_time_sec <= 0.0 ||
        calibration_state.last_update_time_sec == last_calibration_trace_log_time_ ||
        !async_file_logger_.isOpen(AsyncFileLogger::kChannelCalibrationTrace)) {
      return;
    }
    last_calibration_trace_log_time_ = calibration_state.last_update_time_sec;
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(9)
      << calibration_state.last_update_time_sec << ','
      << calibration_state.matched_samples << ','
      << calibration_state.motion_pairs << ','
      << calibration_state.travel_distance << ','
      << calibration_state.total_rotation_deg << ','
      << calibration_state.yaw_rad << ','
      << calibration_state.tx << ','
      << calibration_state.ty << ','
      << calibration_state.residual << ','
      << calibration_state.stable_cycles << ','
      << (calibration_state.converged ? 1 : 0) << ','
      << (calibration_state.prior_loaded ? 1 : 0) << '\n';
  async_file_logger_.enqueue(AsyncFileLogger::kChannelCalibrationTrace, oss.str());
}

void BatonMiniSimpleController::logControlTrace(const PoseState& pose,
                                                double raw_yaw,
                                                double control_yaw,
                                                double desired_yaw,
                                                double yaw_err,
                                                double distance_to_target,
                                                double along_progress,
                                                double cross_track_error,
                                                double completion_tolerance,
                                                double vx,
                                                double wz,
                                                const char* mode) {
  if (!enable_csv_logging_) {
    return;
  }

  if (!async_file_logger_.isOpen(AsyncFileLogger::kChannelControlTrace) ||
      !command_plan_executor_.hasActiveCommand()) {
    return;
  }

  const ActiveCommandStep& active_command = command_plan_executor_.activeCommand();
  const TerminalCommandSequence& active_sequence = command_plan_executor_.activeSequence();
  const size_t total_steps = active_sequence.commands.size();
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(9)
      << ROS_IO::nowSec() << ','
      << active_command.command.seq << ','
      << (command_plan_executor_.activeCommandIndex() + 1) << ','
      << total_steps << ','
      << terminalCommandName(active_command.command.type) << ','
      << active_command.command.value << ','
      << poseSourceName(active_command.pose_source) << ','
      << pose.px << ','
      << pose.py << ','
      << raw_yaw << ','
      << control_yaw << ','
      << active_command.target_x << ','
      << active_command.target_y << ','
      << desired_yaw << ','
      << yaw_err << ','
      << distance_to_target << ','
      << along_progress << ','
      << cross_track_error << ','
      << completion_tolerance << ','
      << vx << ','
      << wz << ','
      << (mode ? mode : "") << '\n';
  async_file_logger_.enqueue(AsyncFileLogger::kChannelControlTrace, oss.str());
}

void BatonMiniSimpleController::logCmdVelCommand(double vx, double wz) {
  if (!enable_csv_logging_) {
    return;
  }

  if (!async_file_logger_.isOpen(AsyncFileLogger::kChannelCmdVel)) {
    return;
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(9)
      << ROS_IO::nowSec() << ','
      << vx << ','
      << wz << '\n';
  async_file_logger_.enqueue(AsyncFileLogger::kChannelCmdVel, oss.str());
}

void BatonMiniSimpleController::controlStep() {
  const int state = system_state_.load();
  const bool state_rx = has_state_frame_.load();
  const bool wheel_pose_ready = pose_tracker_.hasPoseFromSource(kPoseSourceWheelOdom);
  const bool baton_base_ready = pose_tracker_.hasPoseFromSource(kPoseSourceBatonBase);
  const bool has_raw_baton_pose = got_fast_pose_.load() || got_stream_pose_.load();
  const bool motion_pose_ready = wheel_pose_ready || baton_base_ready;
  if (isAlgorithmRunningState(state)) {
    algorithm_start_sent_.store(true);
  }

  const double elapsed = ROS_IO::nowSec() - sdk_login_time_;
  if (!algorithm_start_sent_.load()) {
    if (state_rx && state == static_cast<int>(ready)) {
      tryStartAlgorithm("state_ready", state, state_rx);
    } else if (elapsed >= wait_ready_timeout_) {
      ROS_WARN_THROTTLE(2.0,
                        "[baton_mini_use_demo] start wait timeout %.1fs, force trying start (state_rx=%s state=%s(%d))",
                        elapsed,
                        state_rx ? "YES" : "NO",
                        systemStateName(state),
                        state);
      tryStartAlgorithm("wait_timeout", state, state_rx);
    }
  }

  maybeRestartWhenInitializingStuck(state);
  refreshPreferredControlSource();

  if (enable_fast_odom_tcp_ && !got_fast_pose_.load()) {
    tryEnableFastOdom();
    startFastOdomReceiver();
  }

  maybePrintRuntimeStatus();
  maybeSaveExtrinsicPrior();

  if (!motion_pose_ready) {
    if (!stop_sent_) {
      publishCmdVel(0.0, 0.0);
      stop_sent_ = true;
    }
    if (!waiting_control_pose_logged_) {
      waiting_control_pose_logged_ = true;
      ROS_WARN("[baton_mini_use_demo] waiting control pose: no usable wheel odom or baton_base pose yet");
    }
    waiting_localization_logged_ = false;
    waiting_calibration_logged_ = false;
    return;
  }
  waiting_control_pose_logged_ = false;

  if (!has_raw_baton_pose) {
    if (!waiting_localization_logged_) {
      waiting_localization_logged_ = true;
      if (enable_console_debug_logging_) {
        ROS_WARN("[baton_mini_use_demo] waiting Baton localization data for extrinsic calibration (state=%s(%d))",
                 systemStateName(state),
                 state);
      }
    }
  } else {
    waiting_localization_logged_ = false;
  }

  if (!state_rx || !isAlgorithmRunningState(state)) {
    if (!stop_sent_) {
      publishCmdVel(0.0, 0.0);
      stop_sent_ = true;
    } 
    if (!waiting_running_logged_) {
      waiting_running_logged_ = true;
      ROS_WARN("[baton_mini_use_demo] hold motion: algorithm not running yet (state_rx=%s state=%s(%d))",
               state_rx ? "YES" : "NO",
               systemStateName(state),
               state);
    }
    return;
  }
  waiting_running_logged_ = false;

  if (!using_visual_control_) {
    if (!waiting_calibration_logged_) {
      if (enable_console_debug_logging_) {
        ROS_INFO("[baton_mini_use_demo] wheel odom remains the control source until a frozen Baton extrinsic is ready");
      }
      waiting_calibration_logged_ = true;
    }
  } else {
    waiting_calibration_logged_ = false;
  }

  applyPendingTerminalCommandIfAny();
  executeActiveTerminalCommand();
}

void BatonMiniSimpleController::startTerminalInputThread() {
  if (!enable_terminal_control_) {
    return;
  }
  if (terminal_input_thread_.joinable()) {
    return;
  }

  terminal_input_fd_ = STDIN_FILENO;
  owns_terminal_input_fd_ = false;
  if (::isatty(STDIN_FILENO)) {
    const int tty_fd = ::open("/dev/tty", O_RDONLY | O_NONBLOCK);
    if (tty_fd >= 0) {
      terminal_input_fd_ = tty_fd;
      owns_terminal_input_fd_ = true;
    }
  }

  ROS_INFO("[baton_mini_use_demo] terminal input source: %s",
           owns_terminal_input_fd_ ? "/dev/tty" : "stdin");

  terminal_input_thread_running_.store(true);
  terminal_input_thread_ = std::thread(&BatonMiniSimpleController::terminalInputLoop, this);
  ROS_INFO("[baton_mini_use_demo] terminal input enabled. examples: ahead 1m | right 90deg | ahead 2m then right 90deg then ahead 0.2m");
}

void BatonMiniSimpleController::stopTerminalInputThread() {
  terminal_input_thread_running_.store(false);
  if (terminal_input_thread_.joinable()) {
    terminal_input_thread_.join();
  }
  if (owns_terminal_input_fd_ && terminal_input_fd_ >= 0) {
    ::close(terminal_input_fd_);
  }
  terminal_input_fd_ = STDIN_FILENO;
  owns_terminal_input_fd_ = false;
}

void BatonMiniSimpleController::terminalInputLoop() {
  std::string line_buffer;
  while (ROS_IO::ok() && terminal_input_thread_running_.load() && !shutdown_done_.load()) {
    struct pollfd pfd;
    pfd.fd = terminal_input_fd_;
    pfd.events = POLLIN;
    pfd.revents = 0;

    const int poll_ret = ::poll(&pfd, 1, 200);
    if (poll_ret < 0) {
      if (errno == EINTR) {
        continue;
      }
      ROS_WARN("[baton_mini_use_demo] terminal input poll failed, terminal control disabled");
      break;
    }
    if (poll_ret == 0) {
      continue;
    }
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      ROS_WARN("[baton_mini_use_demo] terminal input fd unavailable, terminal control disabled");
      break;
    }
    if (!(pfd.revents & POLLIN)) {
      continue;
    }

    char ch = 0;
    const ssize_t n = ::read(terminal_input_fd_, &ch, 1);
    if (n <= 0) {
      if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
        continue;
      }
      ROS_WARN("[baton_mini_use_demo] terminal input read ended, terminal control disabled");
      break;
    }

    if (ch == '\r') {
      continue;
    }
    if (ch != '\n') {
      line_buffer.push_back(ch);
      continue;
    }

    uint64_t seq = 0;
    {
      std::lock_guard<std::mutex> lock(command_seq_mutex_);
      seq = ++command_seq_;
    }

    TerminalCommandSequence cmd_sequence;
    std::string err_msg;
    if (!parseTerminalCommandLine(line_buffer, seq, cmd_sequence, err_msg)) {
      if (!line_buffer.empty()) {
        ROS_WARN("[baton_mini_use_demo] invalid command '%s': %s",
                 line_buffer.c_str(),
                 err_msg.c_str());
      }
    } else {
      enqueueTerminalCommand(cmd_sequence);
    }
    line_buffer.clear();
  }

  terminal_input_thread_running_.store(false);
}

void BatonMiniSimpleController::enqueueTerminalCommand(const TerminalCommandSequence& cmd_sequence) {
  command_plan_executor_.enqueue(cmd_sequence);
}

bool BatonMiniSimpleController::tryTakePendingTerminalCommand(TerminalCommandSequence& cmd_sequence) {
  return command_plan_executor_.tryTakePending(cmd_sequence);
}

bool BatonMiniSimpleController::getLatestPose(PoseState& pose) const {
  int pose_source = kPoseSourceNone;
  return pose_tracker_.getCurrentControlPose(pose, pose_source);
}

void BatonMiniSimpleController::applyPendingTerminalCommandIfAny() {
  TerminalCommandSequence cmd_sequence;
  if (!tryTakePendingTerminalCommand(cmd_sequence)) {
    return;
  }

  PoseState pose;
  int pose_source = kPoseSourceNone;
  if (!pose_tracker_.lockPoseForCommand(pose, pose_source)) {
    command_plan_executor_.restorePending(cmd_sequence);
    return;
  }

  const bool interrupted = command_plan_executor_.hasActiveCommand();
  if (!command_plan_executor_.startPlan(
          cmd_sequence, pose, pose_source, min_linear_command_distance_, interrupted)) {
    publishCmdVel(0.0, 0.0);
    stop_sent_ = true;
    ROS_WARN("[baton_mini_use_demo] command ignored #%llu: no executable step remains after filtering",
             static_cast<unsigned long long>(cmd_sequence.seq));
    clearActiveCommand();
  }
}

void BatonMiniSimpleController::completeActiveCommand(const PoseState& pose, const char* reason) {
  const ActiveCommandStep completed_command = command_plan_executor_.activeCommand();
  const TerminalCommandSequence& active_sequence = command_plan_executor_.activeSequence();
  const uint64_t seq = active_sequence.seq;
  const size_t completed_index = command_plan_executor_.activeCommandIndex();
  const size_t total_steps = active_sequence.commands.size();
  publishCmdVel(0.0, 0.0);
  stop_sent_ = true;
  ROS_INFO("[baton_mini_use_demo] command step completed #%llu step %zu/%zu (%s, pose_source=%s) at (%.3f, %.3f)",
           static_cast<unsigned long long>(seq),
           completed_index + 1,
           total_steps,
           reason ? reason : "unknown",
           poseSourceName(completed_command.pose_source),
           pose.px,
           pose.py);

  if (completed_index + 1 < total_steps &&
      command_plan_executor_.activateNextStep(pose, min_linear_command_distance_)) {
    return;
  }

  double prior_validation_travel_hint = 0.0;
  if (!completed_command.is_rotation &&
      completed_command.pose_source == kPoseSourceWheelOdom) {
    prior_validation_travel_hint =
        std::hypot(pose.px - completed_command.start_x, pose.py - completed_command.start_y);
  }
  clearActiveCommand();
  refreshPreferredControlSource(prior_validation_travel_hint);
  logCalibrationSummary(seq, reason);
  maybeSaveExtrinsicPrior();
}

void BatonMiniSimpleController::abortActiveCommand(const char* reason) {
  const ActiveCommandStep& active_command = command_plan_executor_.activeCommand();
  const TerminalCommandSequence& active_sequence = command_plan_executor_.activeSequence();
  publishCmdVel(0.0, 0.0);
  stop_sent_ = true;
  ROS_WARN("[baton_mini_use_demo] command aborted #%llu step %zu/%zu (%s, pose_source=%s)",
           static_cast<unsigned long long>(active_sequence.seq),
           command_plan_executor_.activeCommandIndex() + 1,
           active_sequence.commands.size(),
           reason ? reason : "unknown",
           poseSourceName(active_command.pose_source));
  clearActiveCommand();
}

void BatonMiniSimpleController::clearActiveCommand() {
  calibration_collecting_enabled_.store(false);
  last_calibration_motion_rx_sec_.store(0.0);
  pose_tracker_.unlockPoseSource();
  command_plan_executor_.clearActivePlan();
}

double BatonMiniSimpleController::computeLinearCompletionTolerance(double command_distance) const {
  if (command_distance <= 0.0) {
    return 0.0;
  }

  const double scaled_tolerance = std::max(0.0, command_distance * short_move_tolerance_ratio_);
  const double tolerance_cap = std::max(0.0, std::min(linear_tolerance_, kLinearCompletionToleranceCap));
  const double tolerance_floor =
      std::max(0.0, std::min(min_linear_completion_tolerance_, tolerance_cap));
  const double target_tolerance =
      std::max(tolerance_floor, std::min(tolerance_cap, scaled_tolerance));
  return std::max(0.0, std::min(command_distance, target_tolerance));
}

void BatonMiniSimpleController::executeActiveTerminalCommand() {
  if (!command_plan_executor_.hasActiveCommand()) {
    if (!stop_sent_) {
      publishCmdVel(0.0, 0.0);
      stop_sent_ = true;
    }
    return;
  }

  ActiveCommandStep& active_command = command_plan_executor_.activeCommand();
  const double now_sec = ROS_IO::nowSec();
  if ((now_sec - active_command.started_at_sec) > command_timeout_sec_) {
    abortActiveCommand("timeout");
    return;
  }
  const double last_pose_rx_time_sec = pose_tracker_.lastControlRxTimeSec();
  const bool has_pose_rx_time = last_pose_rx_time_sec > 0.0;
  const double pose_age_sec = has_pose_rx_time ? (now_sec - last_pose_rx_time_sec) : 0.0;
  const bool pose_stale = pose_stale_timeout_sec_ > 0.0 && has_pose_rx_time &&
                          pose_age_sec > pose_stale_timeout_sec_;
  if (pose_stale) {
    if (active_command.no_progress_watch_start_sec <= 0.0) {
      active_command.no_progress_watch_start_sec = now_sec;
    }
    if (!stop_sent_) {
      publishCmdVel(0.0, 0.0);
      stop_sent_ = true;
    }
    if (linear_no_progress_timeout_sec_ > 0.0 &&
        (now_sec - active_command.no_progress_watch_start_sec) >=
            linear_no_progress_timeout_sec_) {
      abortActiveCommand("no_pose_timeout");
    }
    return;
  }
  active_command.no_progress_watch_start_sec = 0.0;

  PoseState pose;
  int pose_source = kPoseSourceNone;
  if (!pose_tracker_.getCurrentControlPose(pose, pose_source)) {
    if (!stop_sent_) {
      publishCmdVel(0.0, 0.0);
      stop_sent_ = true;
    }
    return;
  }
  if (pose_source != active_command.pose_source) {
    abortActiveCommand("pose_source_changed");
    return;
  }

  if (active_command.is_rotation) {
    const double raw_yaw = rawYawFromPose(pose);
    const double yaw = controlYawFromPose(pose);
    const double yaw_delta = normalizeAngleRad(yaw - active_command.last_rotation_yaw);
    active_command.last_rotation_yaw = yaw;
    if (std::fabs(yaw_delta) <= degToRad(kRotationProgressJumpGuardDeg)) {
      active_command.accumulated_rotation_rad +=
          active_command.rotation_direction_sign * yaw_delta;
    } else {
      ROS_WARN_THROTTLE(1.0,
                        "[baton_mini_use_demo] ignore abnormal rotation pose jump %.1fdeg while tracking command #%llu",
                        yaw_delta * 180.0 / kPi,
                        static_cast<unsigned long long>(active_command.command.seq));
    }

    const double remaining_rotation =
        active_command.target_rotation_rad - active_command.accumulated_rotation_rad;
    if (remaining_rotation <= degToRad(yaw_tolerance_deg_)) {
      logControlTrace(pose,
                      raw_yaw,
                      yaw,
                      active_command.target_yaw,
                      remaining_rotation,
                      0.0,
                      active_command.accumulated_rotation_rad,
                      0.0,
                      degToRad(yaw_tolerance_deg_),
                      0.0,
                      0.0,
                      "rotation_complete");
      completeActiveCommand(pose, "rotation_yaw");
      return;
    }

    const double wz = active_command.rotation_direction_sign * std::fabs(angular_speed_);
    logControlTrace(pose,
                    raw_yaw,
                    yaw,
                    active_command.target_yaw,
                    remaining_rotation,
                    0.0,
                    active_command.accumulated_rotation_rad,
                    0.0,
                    degToRad(yaw_tolerance_deg_),
                    0.0,
                    wz,
                    "rotation");
    publishCmdVel(0.0, wz);
    stop_sent_ = false;
    return;
  }

  const double dx = pose.px - active_command.start_x;
  const double dy = pose.py - active_command.start_y;
  const double forward_x = std::cos(active_command.start_yaw);
  const double forward_y = std::sin(active_command.start_yaw);
  const double motion_sign =
      (active_command.command.type == TerminalCommandType::Back) ? -1.0 : 1.0;
  const double along_progress =
      motion_sign * (dx * forward_x + dy * forward_y);
  const double cross_track_error = -forward_y * dx + forward_x * dy;
  const double remain_dx = active_command.target_x - pose.px;
  const double remain_dy = active_command.target_y - pose.py;
  const double distance_to_target = std::hypot(remain_dx, remain_dy);
  const double completion_tolerance = computeLinearCompletionTolerance(active_command.command.value);

  const double raw_yaw = rawYawFromPose(pose);
  const double current_yaw = controlYawFromPose(pose);
  const double max_cross_track_correction = degToRad(kLinearCrossTrackMaxDeg);
  double heading_correction = -motion_sign * kLinearCrossTrackGain * cross_track_error;
  heading_correction = std::max(-max_cross_track_correction,
                                std::min(max_cross_track_correction, heading_correction));
  const double desired_yaw = normalizeAngleRad(active_command.start_yaw + heading_correction);
  const double yaw_err = normalizeAngleRad(desired_yaw - current_yaw);
  const double abs_yaw_err = std::fabs(yaw_err);
  const double slowdown_yaw = degToRad(kLinearHeadingSlowdownDeg);
  const double stop_yaw = degToRad(kLinearHeadingStopDeg);

  double linear_scale = 1.0;
  if (abs_yaw_err >= stop_yaw) {
    linear_scale = 0.0;
  } else if (abs_yaw_err > slowdown_yaw) {
    linear_scale = (stop_yaw - abs_yaw_err) / std::max(1e-6, stop_yaw - slowdown_yaw);
  }

  const double max_linear_speed = std::fabs(linear_speed_);
  const double min_linear_speed = std::min(max_linear_speed, kLinearMinSpeed);
  const double slowdown_distance =
      std::min(std::max(0.0, active_command.command.value),
               std::max(1e-3, max_linear_speed * kLinearSlowdownResponseTimeSec));
  double commanded_linear_speed = max_linear_speed;
  if (distance_to_target < slowdown_distance) {
    const double alpha = std::max(0.0, distance_to_target / std::max(1e-6, slowdown_distance));
    commanded_linear_speed =
        min_linear_speed + (max_linear_speed - min_linear_speed) * alpha;
  }

  const double effective_linear_scale = std::max(0.0, linear_scale);
  const double hard_completion_tolerance =
      std::max(0.0,
               std::min(0.5 * min_linear_completion_tolerance_, 0.5 * completion_tolerance));
  if (distance_to_target <= hard_completion_tolerance) {
    ++active_command.reach_confirm_count;
  } else {
    active_command.reach_confirm_count = 0;
  }

  if (distance_to_target <= completion_tolerance) {
    active_command.completion_zone_entered = true;
  }

  if (active_command.completion_zone_entered) {
    if (!std::isfinite(active_command.best_distance_to_target) ||
        distance_to_target < active_command.best_distance_to_target) {
      active_command.best_distance_to_target = distance_to_target;
      active_command.rebound_confirm_count = 0;
    } else if (distance_to_target >=
               active_command.best_distance_to_target +
                   linear_target_rebound_threshold_) {
      ++active_command.rebound_confirm_count;
    } else {
      active_command.rebound_confirm_count = 0;
    }
  } else {
    active_command.best_distance_to_target = distance_to_target;
    active_command.rebound_confirm_count = 0;
  }

  if (active_command.reach_confirm_count >= linear_reach_confirm_cycles_) {
    logControlTrace(pose,
                    raw_yaw,
                    current_yaw,
                    desired_yaw,
                    yaw_err,
                    distance_to_target,
                    along_progress,
                    cross_track_error,
                    completion_tolerance,
                    0.0,
                    0.0,
                    "target_close");
    completeActiveCommand(pose, "target_close");
    return;
  }

  if (active_command.completion_zone_entered &&
      active_command.rebound_confirm_count >= linear_reach_confirm_cycles_) {
    logControlTrace(pose,
                    raw_yaw,
                    current_yaw,
                    desired_yaw,
                    yaw_err,
                    distance_to_target,
                    along_progress,
                    cross_track_error,
                    completion_tolerance,
                    0.0,
                    0.0,
                    "target_rebound");
    completeActiveCommand(pose, "target_rebound");
    return;
  }

  const double vx = motion_sign * commanded_linear_speed * effective_linear_scale;
  const double max_wz = std::fabs(angular_speed_);
  const double wz = std::max(-max_wz, std::min(max_wz, kLinearYawGain * yaw_err));
  logControlTrace(pose,
                  raw_yaw,
                  current_yaw,
                  desired_yaw,
                  yaw_err,
                  distance_to_target,
                  along_progress,
                  cross_track_error,
                  completion_tolerance,
                  vx,
                  wz,
                  "translate");
  publishCmdVel(vx, wz);
  stop_sent_ = false;
}

void BatonMiniSimpleController::publishCmdVel(double vx, double wz) {
  ros_io_->publishCmdVel(vx, wz);
  logCmdVelCommand(vx, wz);
}

void BatonMiniSimpleController::publishOdom(const PoseState& pose) {
  ros_io_->publishOdom(pose);
}

}  // namespace baton_mini_use_demo

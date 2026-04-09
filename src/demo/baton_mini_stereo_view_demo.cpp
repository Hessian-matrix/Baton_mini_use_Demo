#include "demo/baton_mini_stereo_view_demo.h"

#include <arpa/inet.h>
#include <errno.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstdint>
#include <exception>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <thread>
#include <vector>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

namespace baton_mini_use_demo {

namespace {

constexpr double kLocalInterfaceDetectWaitSec = 3.0;
constexpr double kLocalInterfaceDetectRetryIntervalSec = 0.25;
constexpr double kLocalInterfaceStaticApplyWaitSec = 1.0;
constexpr int kLocalInterfaceStaticPrefixLen = 24;
constexpr int kLocalInterfaceStaticHostOctet = 13;
constexpr int kStreamChannel = 1;
constexpr double kStatusLogPeriodSec = 5.0;
constexpr double kStateWaitLogPeriodSec = 2.0;
constexpr double kImageEnableRetrySec = 2.0;
constexpr int kDefaultImageWidth = 640;
constexpr int kDefaultImageHeight = 480;
constexpr int kDefaultDisplayWindowWidth = kDefaultImageWidth * 2;
constexpr int kDefaultDisplayWindowHeight = kDefaultImageHeight;
constexpr size_t kImageBufferSize = static_cast<size_t>(kDefaultImageWidth) *
                                    static_cast<size_t>(kDefaultImageHeight);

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
  char buffer[32] = {0};
  std::snprintf(buffer, sizeof(buffer), "%d.%d.%d.%d", a, b, c, d);
  return buffer;
}

std::string deriveStaticInterfaceIpv4(const std::string& server_ip_addr) {
  int octets[4] = {0, 0, 0, 0};
  if (!parseIpv4Octets(server_ip_addr, octets)) {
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

  const std::string up_cmd =
      std::string(ipToolPath()) + " link set dev " + ifname + " up >/dev/null 2>&1";
  if (!runShellCommand(up_cmd)) {
    return false;
  }

  const std::string addr_cmd = std::string(ipToolPath()) + " addr replace " + ip + "/" +
                               std::to_string(prefix_len) + " dev " + ifname +
                               " >/dev/null 2>&1";
  return runShellCommand(addr_cmd);
}

bool removeInterfaceIpv4(const std::string& ifname,
                         const std::string& ip,
                         int prefix_len) {
  if (ifname.empty() || !isValidIpv4(ip) || prefix_len <= 0) {
    return false;
  }

  const std::string addr_cmd = std::string(ipToolPath()) + " addr del " + ip + "/" +
                               std::to_string(prefix_len) + " dev " + ifname +
                               " >/dev/null 2>&1";
  return runShellCommand(addr_cmd);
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

  struct sockaddr_in* addr = reinterpret_cast<struct sockaddr_in*>(&ifr.ifr_addr);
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

bool detectLocalIpByRoute(const std::string& server_ip_addr,
                          int server_port,
                          std::string& out_ip) {
  if (!isValidIpv4(server_ip_addr)) {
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
  if (::inet_pton(AF_INET, server_ip_addr.c_str(), &remote_addr.sin_addr) != 1) {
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

cv::Mat makeLabeledFrame(const cv::Mat& image, const std::string& label) {
  cv::Mat mono;
  if (image.empty()) {
    mono = cv::Mat::zeros(kDefaultImageHeight, kDefaultImageWidth, CV_8UC1);
  } else if (image.type() == CV_8UC1) {
    mono = image;
  } else {
    cv::cvtColor(image, mono, cv::COLOR_BGR2GRAY);
  }

  cv::Mat color;
  cv::cvtColor(mono, color, cv::COLOR_GRAY2BGR);
  cv::putText(color,
              label,
              cv::Point(18, 36),
              cv::FONT_HERSHEY_SIMPLEX,
              0.9,
              cv::Scalar(0, 255, 0),
              2,
              cv::LINE_AA);
  return color;
}

}  // namespace

class StereoTcpReceiver {
public:
  typedef std::function<void(const cv::Mat&)> ImageCallback;

  StereoTcpReceiver(const std::string& server_ip,
                    int port,
                    const std::string& name,
                    const ImageCallback& image_callback)
      : server_ip_(server_ip),
        port_(port),
        name_(name),
        image_callback_(image_callback),
        sockfd_(-1),
        running_(true),
        connected_(false),
        buffer_(kImageBufferSize, 0) {
    worker_ = std::thread(&StereoTcpReceiver::recvLoop, this);
  }

  ~StereoTcpReceiver() { stop(); }

  void stop() {
    if (!running_.exchange(false)) {
      return;
    }
    closeSocket();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  enum ReceiveResult {
    kReceiveOk = 0,
    kReceiveTimeout = 1,
    kReceiveDisconnected = 2
  };

  bool connectSocket() {
    closeSocket();

    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
      ROS_IO::warn("[baton_mini_stereo_view_demo] %s socket create failed: %s",
                   name_.c_str(),
                   std::strerror(errno));
      return false;
    }

    struct timeval timeout;
    timeout.tv_sec = 1;
    timeout.tv_usec = 0;
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    ::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

    struct sockaddr_in server_addr;
    std::memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(port_);
    if (::inet_pton(AF_INET, server_ip_.c_str(), &server_addr.sin_addr) != 1) {
      ROS_IO::error("[baton_mini_stereo_view_demo] invalid server_ip for %s receiver: %s",
                    name_.c_str(),
                    server_ip_.c_str());
      ::close(fd);
      return false;
    }

    if (::connect(fd, reinterpret_cast<struct sockaddr*>(&server_addr), sizeof(server_addr)) < 0) {
      ROS_IO::warn("[baton_mini_stereo_view_demo] %s TCP connect %s:%d failed: %s",
                   name_.c_str(),
                   server_ip_.c_str(),
                   port_,
                   std::strerror(errno));
      ::close(fd);
      return false;
    }

    sockfd_.store(fd);
    connected_.store(true);
    ROS_IO::info("[baton_mini_stereo_view_demo] %s TCP connected: %s:%d",
                 name_.c_str(),
                 server_ip_.c_str(),
                 port_);
    return true;
  }

  void closeSocket() {
    connected_.store(false);
    const int fd = sockfd_.exchange(-1);
    if (fd >= 0) {
      ::shutdown(fd, SHUT_RDWR);
      ::close(fd);
    }
  }

  bool recvExact(uint8_t* dst, size_t len, bool& timed_out) {
    timed_out = false;
    size_t total_received = 0;
    while (running_.load() && total_received < len) {
      const int fd = sockfd_.load();
      if (fd < 0) {
        return false;
      }

      const ssize_t received =
          ::recv(fd, reinterpret_cast<char*>(dst) + total_received, len - total_received, 0);
      if (received > 0) {
        total_received += static_cast<size_t>(received);
        continue;
      }
      if (received == 0) {
        return false;
      }
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        timed_out = true;
        return false;
      }
      return false;
    }
    return running_.load() && total_received == len;
  }

  ReceiveResult receiveFrame(cv::Mat& image) {
    uint32_t net_size = 0;
    bool timed_out = false;
    if (!recvExact(reinterpret_cast<uint8_t*>(&net_size), sizeof(net_size), timed_out)) {
      return timed_out ? kReceiveTimeout : kReceiveDisconnected;
    }

    const uint32_t img_size = ntohl(net_size);
    if (img_size == 0 || img_size > buffer_.size()) {
      ROS_IO::warn("[baton_mini_stereo_view_demo] %s unexpected image size: %u",
                   name_.c_str(),
                   img_size);
      return kReceiveDisconnected;
    }

    timed_out = false;
    if (!recvExact(buffer_.data(), img_size, timed_out)) {
      return timed_out ? kReceiveTimeout : kReceiveDisconnected;
    }

    image = cv::Mat(kDefaultImageHeight, kDefaultImageWidth, CV_8UC1, buffer_.data()).clone();
    return kReceiveOk;
  }

  void recvLoop() {
    while (running_.load()) {
      if (!connected_.load()) {
        if (!connectSocket()) {
          ROS_IO::sleepForSeconds(1.0);
          continue;
        }
      }

      cv::Mat image;
      const ReceiveResult result = receiveFrame(image);
      if (!running_.load()) {
        break;
      }
      if (result == kReceiveOk) {
        image_callback_(image);
        continue;
      }
      if (result == kReceiveTimeout) {
        continue;
      }

      ROS_IO::warn("[baton_mini_stereo_view_demo] %s TCP stream disconnected, retrying",
                   name_.c_str());
      closeSocket();
      ROS_IO::sleepForSeconds(0.5);
    }

    closeSocket();
  }

private:
  std::string server_ip_;
  int port_;
  std::string name_;
  ImageCallback image_callback_;
  std::atomic<int> sockfd_;
  std::atomic<bool> running_;
  std::atomic<bool> connected_;
  std::vector<uint8_t> buffer_;
  std::thread worker_;
};

BatonMiniStereoViewDemo::BatonMiniStereoViewDemo()
    : ros_io_(new ROS_IO()),
      command_port_(8000),
      local_interface_static_prefix_len_(kLocalInterfaceStaticPrefixLen),
      display_window_width_(kDefaultDisplayWindowWidth),
      display_window_height_(kDefaultDisplayWindowHeight),
      loop_rate_hz_(30.0),
      enable_display_(true),
      sdk_initialized_(false),
      logged_in_(false),
      stream_connected_(false),
      local_interface_static_ip_applied_(false),
      shutdown_done_(false),
      stop_requested_(false),
      left_ready_(false),
      right_ready_(false),
      has_state_frame_(false),
      display_window_created_(false),
      left_frame_count_(0),
      right_frame_count_(0),
      system_state_(static_cast<int>(ready)),
      last_status_log_time_sec_(0.0),
      last_image_enable_try_time_sec_(0.0),
      stream_handle_(nullptr) {}

BatonMiniStereoViewDemo::~BatonMiniStereoViewDemo() { shutdown(); }

bool BatonMiniStereoViewDemo::init() {
  ros_io_->param<std::string>("server_ip", server_ip_, "192.168.1.10");
  ros_io_->param<std::string>("local_ip", local_ip_, "");
  ros_io_->param<std::string>("local_interface", local_interface_, "usb0");
  ros_io_->param<std::string>("local_interface_static_ip", local_interface_static_ip_config_, "");
  ros_io_->param<int>("local_interface_static_prefix_len",
                      local_interface_static_prefix_len_,
                      kLocalInterfaceStaticPrefixLen);
  ros_io_->param<std::string>("display_window_name",
                              display_window_name_,
                              std::string("baton_mini_stereo_view_demo"));
  ros_io_->param<int>(
      "display_window_width", display_window_width_, kDefaultDisplayWindowWidth);
  ros_io_->param<int>(
      "display_window_height", display_window_height_, kDefaultDisplayWindowHeight);
  ros_io_->param<double>("loop_rate_hz", loop_rate_hz_, 30.0);
  ros_io_->param<bool>("enable_display", enable_display_, true);

  if (!isValidIpv4(server_ip_)) {
    ROS_IO::error("[baton_mini_stereo_view_demo] invalid server_ip: %s", server_ip_.c_str());
    return false;
  }
  if (!local_ip_.empty() && !isValidIpv4(local_ip_)) {
    ROS_IO::error("[baton_mini_stereo_view_demo] invalid local_ip: %s", local_ip_.c_str());
    return false;
  }
  if (!local_interface_static_ip_config_.empty() &&
      !isValidIpv4(local_interface_static_ip_config_)) {
    ROS_IO::error("[baton_mini_stereo_view_demo] invalid local_interface_static_ip: %s",
                  local_interface_static_ip_config_.c_str());
    return false;
  }
  if (local_interface_static_prefix_len_ < 1 || local_interface_static_prefix_len_ > 32) {
    local_interface_static_prefix_len_ = kLocalInterfaceStaticPrefixLen;
  }
  if (loop_rate_hz_ <= 0.0) {
    loop_rate_hz_ = 30.0;
  }
  if (display_window_width_ <= 0) {
    ROS_IO::warn("[baton_mini_stereo_view_demo] invalid display_window_width=%d, fallback to %d",
                 display_window_width_,
                 kDefaultDisplayWindowWidth);
    display_window_width_ = kDefaultDisplayWindowWidth;
  }
  if (display_window_height_ <= 0) {
    ROS_IO::warn(
        "[baton_mini_stereo_view_demo] invalid display_window_height=%d, fallback to %d",
        display_window_height_,
        kDefaultDisplayWindowHeight);
    display_window_height_ = kDefaultDisplayWindowHeight;
  }

  if (!detectOrAssignLocalIp()) {
    return false;
  }
  if (!initSdk()) {
    return false;
  }
  if (!initDisplayWindow()) {
    return false;
  }

  ROS_IO::info("[baton_mini_stereo_view_demo] stereo preview ready: server_ip=%s local_ip=%s window=%s display=%s size=%dx%d",
               server_ip_.c_str(),
               local_ip_.c_str(),
               display_window_name_.c_str(),
               enable_display_ ? "ON" : "OFF",
               display_window_width_,
               display_window_height_);
  ROS_IO::info("[baton_mini_stereo_view_demo] waiting for image stream");
  if (enable_display_) {
    ROS_IO::info("[baton_mini_stereo_view_demo] press ESC or q in the preview window to exit");
  }
  return true;
}

void BatonMiniStereoViewDemo::run() {
  ROS_IO::LoopRate rate(loop_rate_hz_);
  while (ROS_IO::ok() && !stop_requested_.load()) {
    manageStreamingState();
    ROS_IO::spinOnce();
    renderFrame();
    rate.sleep();
  }
}

void vio_call BatonMiniStereoViewDemo::connectCallback(int state, void* userData) {
  if (!userData) {
    return;
  }
  static_cast<BatonMiniStereoViewDemo*>(userData)->onConnectState(state);
}

void vio_call BatonMiniStereoViewDemo::eventCallback(const char* data,
                                                     int length,
                                                     void* userData) {
  if (!userData) {
    return;
  }
  static_cast<BatonMiniStereoViewDemo*>(userData)->onEvent(data, length);
}

void vio_call BatonMiniStereoViewDemo::streamCallback(int channel,
                                                      const vio_frame_info_s* frameInfo,
                                                      const char* frameData,
                                                      void* userData) {
  if (!userData) {
    return;
  }
  static_cast<BatonMiniStereoViewDemo*>(userData)->onStreamFrame(channel, frameInfo, frameData);
}

bool BatonMiniStereoViewDemo::initSdk() {
  if (!net_vio_sdk_init()) {
    ROS_IO::error("[baton_mini_stereo_view_demo] net_vio_sdk_init failed");
    return false;
  }
  sdk_initialized_ = true;

  vio_login_info_s login_info;
  std::memset(&login_info, 0, sizeof(login_info));
  std::strncpy(login_info.ipaddr, server_ip_.c_str(), sizeof(login_info.ipaddr) - 1);
  login_info.port = command_port_;
  login_info.userData = this;
  login_info.connect_cb = &BatonMiniStereoViewDemo::connectCallback;
  login_info.event_cb = &BatonMiniStereoViewDemo::eventCallback;

  loginHandle = net_vio_login(login_info);
  if (!loginHandle) {
    ROS_IO::error("[baton_mini_stereo_view_demo] SDK login failed");
    net_vio_sdk_exit();
    sdk_initialized_ = false;
    return false;
  }

  logged_in_ = true;
  if (baton_client_ipaddress(local_ip_.c_str()) != 0) {
    ROS_IO::warn("[baton_mini_stereo_view_demo] set client ip failed: %s", local_ip_.c_str());
  }

  stream_handle_ =
      net_vio_stream_connect(loginHandle, kStreamChannel, &BatonMiniStereoViewDemo::streamCallback);
  if (!stream_handle_) {
    ROS_IO::error("[baton_mini_stereo_view_demo] net_vio_stream_connect failed");
    shutdown();
    return false;
  }
  stream_connected_ = true;
  return true;
}

bool BatonMiniStereoViewDemo::detectOrAssignLocalIp() {
  local_interface_static_ip_applied_ = false;
  local_interface_static_ip_.clear();
  if (!local_ip_.empty()) {
    ROS_IO::info("[baton_mini_stereo_view_demo] local_ip using manual config: %s",
                 local_ip_.c_str());
    return true;
  }

  std::string detected_ip;
  bool detected_by_interface = false;
  if (!local_interface_.empty()) {
    detected_by_interface = detectLocalIpByInterfaceWithRetry(local_interface_,
                                                              kLocalInterfaceDetectWaitSec,
                                                              kLocalInterfaceDetectRetryIntervalSec,
                                                              detected_ip);
    if (!detected_by_interface) {
      const std::string static_ip = !local_interface_static_ip_config_.empty()
                                        ? local_interface_static_ip_config_
                                        : deriveStaticInterfaceIpv4(server_ip_);
      if (!static_ip.empty()) {
        ROS_IO::warn("[baton_mini_stereo_view_demo] interface %s has no IPv4, try static local_ip %s/%d",
                     local_interface_.c_str(),
                     static_ip.c_str(),
                     local_interface_static_prefix_len_);
        if (configureInterfaceIpv4(local_interface_, static_ip, local_interface_static_prefix_len_) &&
            detectLocalIpByInterfaceWithRetry(local_interface_,
                                              kLocalInterfaceStaticApplyWaitSec,
                                              kLocalInterfaceDetectRetryIntervalSec,
                                              detected_ip)) {
          local_interface_static_ip_applied_ = true;
          local_interface_static_ip_ = static_ip;
          detected_by_interface = true;
        }
      }
    }
  }

  if (detected_by_interface) {
    local_ip_ = detected_ip;
    ROS_IO::info("[baton_mini_stereo_view_demo] local_ip detected on %s: %s",
                 local_interface_.c_str(),
                 local_ip_.c_str());
    return true;
  }

  if (detectLocalIpByRoute(server_ip_, command_port_, detected_ip)) {
    local_ip_ = detected_ip;
    ROS_IO::info("[baton_mini_stereo_view_demo] local_ip detected by route: %s", local_ip_.c_str());
    return true;
  }

  ROS_IO::error("[baton_mini_stereo_view_demo] failed to auto-detect local_ip");
  return false;
}

bool BatonMiniStereoViewDemo::initDisplayWindow() {
  if (!enable_display_) {
    return true;
  }

  try {
    cv::namedWindow(display_window_name_, cv::WINDOW_NORMAL);
    cv::resizeWindow(display_window_name_, display_window_width_, display_window_height_);
    display_window_created_.store(true);
    return true;
  } catch (const cv::Exception& ex) {
    ROS_IO::error("[baton_mini_stereo_view_demo] failed to create preview window: %s", ex.what());
    return false;
  }
}

bool BatonMiniStereoViewDemo::startImageReceivers() {
  if (left_receiver_ || right_receiver_) {
    return true;
  }

  try {
    left_receiver_.reset(new StereoTcpReceiver(server_ip_,
                                               9997,
                                               "left",
                                               std::bind(&BatonMiniStereoViewDemo::onLeftImage,
                                                         this,
                                                         std::placeholders::_1)));
    right_receiver_.reset(new StereoTcpReceiver(server_ip_,
                                                9998,
                                                "right",
                                                std::bind(&BatonMiniStereoViewDemo::onRightImage,
                                                          this,
                                                          std::placeholders::_1)));
  } catch (const std::exception& ex) {
    right_receiver_.reset();
    left_receiver_.reset();
    ROS_IO::error("[baton_mini_stereo_view_demo] failed to start image receivers: %s", ex.what());
    return false;
  } catch (...) {
    right_receiver_.reset();
    left_receiver_.reset();
    ROS_IO::error("[baton_mini_stereo_view_demo] failed to start image receivers");
    return false;
  }

  ROS_IO::info("[baton_mini_stereo_view_demo] image TCP receivers started");
  return true;
}

void BatonMiniStereoViewDemo::shutdown() {
  if (shutdown_done_.exchange(true)) {
    return;
  }

  stop_requested_.store(true);
  if (logged_in_ && loginHandle) {
    baton_open_image_recv(none);
  }

  if (right_receiver_) {
    right_receiver_->stop();
    right_receiver_.reset();
  }
  if (left_receiver_) {
    left_receiver_->stop();
    left_receiver_.reset();
  }

  if (stream_connected_ && stream_handle_) {
    net_vio_stream_disconnect(stream_handle_);
    stream_handle_ = nullptr;
    stream_connected_ = false;
  }

  if (display_window_created_.load()) {
    try {
      cv::destroyWindow(display_window_name_);
    } catch (...) {
    }
    display_window_created_.store(false);
  }

  if (logged_in_ && loginHandle) {
    net_vio_logout(loginHandle);
    loginHandle = nullptr;
    logged_in_ = false;
  }
  if (sdk_initialized_) {
    net_vio_sdk_exit();
    sdk_initialized_ = false;
  }

  if (local_interface_static_ip_applied_ && !local_interface_.empty() &&
      !local_interface_static_ip_.empty()) {
    removeInterfaceIpv4(local_interface_,
                        local_interface_static_ip_,
                        local_interface_static_prefix_len_);
    local_interface_static_ip_applied_ = false;
    local_interface_static_ip_.clear();
  }
}

void BatonMiniStereoViewDemo::onConnectState(int state) {
  if (state == 1) {
    ROS_IO::info("[baton_mini_stereo_view_demo] SDK connected");
  } else if (state == 0) {
    ROS_IO::warn("[baton_mini_stereo_view_demo] SDK disconnected");
  } else if (state == -1) {
    ROS_IO::error("[baton_mini_stereo_view_demo] SDK connect error");
  } else if (state == -2) {
    ROS_IO::warn("[baton_mini_stereo_view_demo] SDK keepalive thread exit");
  }
}

void BatonMiniStereoViewDemo::onEvent(const char* data, int length) {
  if (!data || length <= 0) {
    return;
  }
  ROS_IO::info("[baton_mini_stereo_view_demo] event: %.*s", length, data);
}

void BatonMiniStereoViewDemo::onStreamFrame(int channel,
                                            const vio_frame_info_s* frameInfo,
                                            const char* frameData) {
  if (channel != kStreamChannel || !frameInfo || !frameData) {
    return;
  }

  if (frameInfo->type != vio_frame_sys_state || frameInfo->length <= 0) {
    return;
  }

  const int new_state = static_cast<int>(
      static_cast<unsigned char>(frameData[frameInfo->length - 1]));
  const int old_state = system_state_.exchange(new_state);
  has_state_frame_.store(true);

  if (old_state != new_state) {
    ROS_IO::info("[baton_mini_stereo_view_demo] system state changed: %s(%d) -> %s(%d)",
                 systemStateName(old_state),
                 old_state,
                 systemStateName(new_state),
                 new_state);
  }

}

void BatonMiniStereoViewDemo::onLeftImage(const cv::Mat& image) {
  std::lock_guard<std::mutex> lock(image_mutex_);
  left_image_ = image.clone();
  const bool first_frame = !left_ready_.exchange(!left_image_.empty());
  left_frame_count_.fetch_add(1);
  if (first_frame && !left_image_.empty()) {
    ROS_IO::info("[baton_mini_stereo_view_demo] first left frame received");
  }
}

void BatonMiniStereoViewDemo::onRightImage(const cv::Mat& image) {
  std::lock_guard<std::mutex> lock(image_mutex_);
  right_image_ = image.clone();
  const bool first_frame = !right_ready_.exchange(!right_image_.empty());
  right_frame_count_.fetch_add(1);
  if (first_frame && !right_image_.empty()) {
    ROS_IO::info("[baton_mini_stereo_view_demo] first right frame received");
  }
}

void BatonMiniStereoViewDemo::manageStreamingState() {
  const double now_sec = ROS_IO::nowSec();
  if (!startImageReceivers()) {
    stop_requested_.store(true);
    return;
  }

  if (!left_ready_.load() && !right_ready_.load() &&
      (now_sec - last_image_enable_try_time_sec_) >= kImageEnableRetrySec) {
    last_image_enable_try_time_sec_ = now_sec;
    const int ret = baton_open_image_recv(stereo);
    if (ret == 0) {
      ROS_IO::info("[baton_mini_stereo_view_demo] image stream enable command sent");
    } else {
      ROS_IO::warn("[baton_mini_stereo_view_demo] image stream enable command failed: ret=%d", ret);
    }
  }
}

void BatonMiniStereoViewDemo::maybeLogStatus() {
  const double now_sec = ROS_IO::nowSec();
  if ((now_sec - last_status_log_time_sec_) < kStatusLogPeriodSec) {
    return;
  }

  last_status_log_time_sec_ = now_sec;
  const int state = system_state_.load();
  ROS_IO::info(
      "[baton_mini_stereo_view_demo] state=%s(%d) state_rx=%s frames: left=%llu right=%llu ready=(%s,%s)",
      systemStateName(state),
      state,
      has_state_frame_.load() ? "YES" : "NO",
      left_frame_count_.load(),
      right_frame_count_.load(),
      left_ready_.load() ? "YES" : "NO",
      right_ready_.load() ? "YES" : "NO");
}

void BatonMiniStereoViewDemo::renderFrame() {
  maybeLogStatus();
  if (!enable_display_) {
    return;
  }

  const cv::Mat display = composeDisplayFrame();
  try {
    cv::imshow(display_window_name_, display);
  } catch (const cv::Exception& ex) {
    ROS_IO::error("[baton_mini_stereo_view_demo] imshow failed: %s", ex.what());
    stop_requested_.store(true);
    return;
  }

  const int key = cv::waitKey(1);
  if (key == 27 || key == 'q' || key == 'Q') {
    ROS_IO::info("[baton_mini_stereo_view_demo] exit requested from preview window");
    stop_requested_.store(true);
  }
}

cv::Mat BatonMiniStereoViewDemo::composeDisplayFrame() const {
  cv::Mat left;
  cv::Mat right;
  {
    std::lock_guard<std::mutex> lock(image_mutex_);
    left = left_image_.clone();
    right = right_image_.clone();
  }

  cv::Mat left_display = makeLabeledFrame(left, left.empty() ? "LEFT - waiting" : "LEFT");
  cv::Mat right_display = makeLabeledFrame(right, right.empty() ? "RIGHT - waiting" : "RIGHT");

  cv::Mat combined;
  cv::hconcat(left_display, right_display, combined);
  return combined;
}

}  // namespace baton_mini_use_demo

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>

#include <opencv2/core/mat.hpp>

#include "baton_cmd.h"
#include "io/ros_interface.h"

namespace baton_mini_use_demo {

class StereoTcpReceiver;

class BatonMiniStereoViewDemo {
public:
  BatonMiniStereoViewDemo();
  ~BatonMiniStereoViewDemo();

  bool init();
  void run();

private:
  static void vio_call connectCallback(int state, void* userData);
  static void vio_call eventCallback(const char* data, int length, void* userData);
  static void vio_call streamCallback(
      int channel, const vio_frame_info_s* frameInfo, const char* frameData, void* userData);

  bool initSdk();
  bool detectOrAssignLocalIp();
  bool initDisplayWindow();
  bool startImageReceivers();
  void shutdown();

  void onConnectState(int state);
  void onEvent(const char* data, int length);
  void onStreamFrame(int channel, const vio_frame_info_s* frameInfo, const char* frameData);
  void onLeftImage(const cv::Mat& image);
  void onRightImage(const cv::Mat& image);
  void manageStreamingState();
  void maybeLogStatus();
  void renderFrame();
  cv::Mat composeDisplayFrame() const;

private:
  std::unique_ptr<ROS_IO> ros_io_;

  std::string server_ip_;
  std::string local_ip_;
  std::string local_interface_;
  std::string local_interface_static_ip_config_;
  std::string local_interface_static_ip_;
  std::string display_window_name_;

  int command_port_;
  int local_interface_static_prefix_len_;
  int display_window_width_;
  int display_window_height_;
  double loop_rate_hz_;
  bool enable_display_;

  bool sdk_initialized_;
  bool logged_in_;
  bool stream_connected_;
  bool local_interface_static_ip_applied_;

  std::atomic<bool> shutdown_done_;
  std::atomic<bool> stop_requested_;
  std::atomic<bool> left_ready_;
  std::atomic<bool> right_ready_;
  std::atomic<bool> has_state_frame_;
  std::atomic<bool> display_window_created_;
  std::atomic<unsigned long long> left_frame_count_;
  std::atomic<unsigned long long> right_frame_count_;
  std::atomic<int> system_state_;
  double last_status_log_time_sec_;
  double last_image_enable_try_time_sec_;

  mutable std::mutex image_mutex_;
  cv::Mat left_image_;
  cv::Mat right_image_;

  HANDLE stream_handle_;
  std::unique_ptr<StereoTcpReceiver> left_receiver_;
  std::unique_ptr<StereoTcpReceiver> right_receiver_;
};

}  // namespace baton_mini_use_demo

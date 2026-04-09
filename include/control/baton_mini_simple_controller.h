#pragma once

#include <atomic>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "logging/async_file_logger.h"
#include "baton_cmd.h"
#include "calibration/extrinsic_calibrator.h"
#include "control/command_plan_executor.h"
#include "io/fast_odom_tcp_receiver.h"
#include "io/ros_interface.h"
#include "parsing/terminal_command_parser.h"
#include "tracking/pose_tracker.h"

namespace baton_mini_use_demo {

class BatonMiniSimpleController {
public:
  BatonMiniSimpleController();
  ~BatonMiniSimpleController();

  bool init();
  void run();

private:
  struct ControlExtrinsicState {
    bool active;
    bool dirty;
    double yaw_rad;
    double tx;
    double ty;
    double residual;
    double activated_time;
  };

  struct LoadedPriorExtrinsicState {
    bool available;
    bool validated_for_control;
    double yaw_rad;
    double tx;
    double ty;
    double residual;
  };

  static void vio_call connectCallback(int state, void* userData);
  static void vio_call eventCallback(const char* data, int length, void* userData);
  static void vio_call streamCallback(
      int channel,
      const vio_frame_info_s* frameInfo,
      const char* frameData,
      void* userData);

  bool initSdk();
  void shutdown();

  void onConnectState(int state);
  void onEvent(const char* data, int length);
  void onStreamFrame(int channel, const vio_frame_info_s* frameInfo, const char* frameData);
  void onFastOdomPacket(const FastOdomPacket& odom);

  void updatePoseFromStream(const char* frameData, unsigned int frameLen);
  void onRawBatonPose(const PoseState& pose, int pose_source, double rx_time_sec);
  void updateControlPose(const PoseState& pose, int pose_source);
  void refreshPreferredControlSource(double prior_validation_travel_hint = 0.0);
  void logCalibrationSummary(uint64_t command_seq, const char* reason);
  void maybeSaveExtrinsicPrior();
  void maybeActivateValidatedPrior(const ExtrinsicCalibrationState& calibration_state,
                                   const char* reason,
                                   double validation_travel_hint);
  void maybePromoteControlExtrinsic(const ExtrinsicCalibrationState& calibration_state,
                                    const char* reason);
  bool hasActiveControlExtrinsic() const;
  bool getControlExtrinsicState(ControlExtrinsicState& state) const;
  bool transformRawBatonToControlBase(const PoseState& raw_pose, PoseState& base_pose) const;
  bool shouldUseBatonRawSource(int pose_source, double rx_time_sec) const;
  bool shouldCollectCalibrationSamples(double rx_time_sec) const;

  bool tryStopAlgorithm(const char* reason, int state, bool has_state_frame, bool force_if_unknown);
  bool tryStartAlgorithm(const char* reason, int state, bool has_state_frame);
  void maybeRestartWhenInitializingStuck(int state);
  void maybePrintRuntimeStatus();
  void tryEnableFastOdom();
  void startFastOdomReceiver();
  void printSmartStatus(const char* tag);
  void controlStep();
  bool initCompareLogs();
  void closeCompareLogs();
  void onWheelOdom(OdomConstPtrRef msg);
  double rawYawFromPose(const PoseState& pose) const;
  double controlYawFromPose(const PoseState& pose) const;
  void logBatonPoseSample(const PoseState& raw_pose,
                          int pose_source,
                          const PoseState* baton_base_pose,
                          const ExtrinsicCalibrationState& calibration_state);
  void logCalibrationTrace(const ExtrinsicCalibrationState& calibration_state);
  void logControlTrace(const PoseState& pose,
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
                       const char* mode);
  void logCmdVelCommand(double vx, double wz);

  void startTerminalInputThread();
  void stopTerminalInputThread();
  void terminalInputLoop();
  void enqueueTerminalCommand(const TerminalCommandSequence& cmd_sequence);
  bool tryTakePendingTerminalCommand(TerminalCommandSequence& cmd_sequence);
  bool getLatestPose(PoseState& pose) const;
  void applyPendingTerminalCommandIfAny();
  void completeActiveCommand(const PoseState& pose, const char* reason);
  void abortActiveCommand(const char* reason);
  void executeActiveTerminalCommand();
  void clearActiveCommand();
  double computeLinearCompletionTolerance(double command_distance) const;

  void publishCmdVel(double vx, double wz);
  void publishOdom(const PoseState& pose);

private:
  std::unique_ptr<ROS_IO> ros_io_;

  std::string server_ip_;
  std::string local_ip_;
  std::string cmd_vel_topic_;
  std::string odom_topic_;
  std::string wheel_odom_topic_;
  std::string log_root_dir_;
  std::string log_session_dir_;

  int command_port_;
  double linear_speed_;
  double linear_tolerance_;
  double min_linear_completion_tolerance_;
  double linear_target_rebound_threshold_;
  double min_linear_command_distance_;
  double short_move_tolerance_ratio_;
  double angular_speed_;
  double yaw_tolerance_deg_;
  double command_timeout_sec_;
  double pose_stale_timeout_sec_;
  double linear_no_progress_timeout_sec_;
  int linear_reach_confirm_cycles_;
  double control_rate_;
  double wait_ready_timeout_;
  bool enable_auto_algo_restart_;
  double initializing_stuck_timeout_;
  double restart_cooldown_;
  int max_init_restart_times_;
  std::string local_interface_;

  bool enable_fast_odom_tcp_;
  int fast_odom_port_;
  double fast_odom_switch_retry_interval_;
  bool local_ip_manual_override_;
  bool local_interface_static_ip_applied_;
  std::string local_interface_static_ip_config_;
  int local_interface_static_prefix_len_;
  std::string local_interface_static_ip_;

  std::string extrinsic_file_path_;
  size_t extrinsic_max_samples_;
  double extrinsic_solve_interval_sec_;
  double extrinsic_match_time_tolerance_sec_;
  double extrinsic_min_pair_translation_;
  double extrinsic_min_pair_rotation_deg_;
  double extrinsic_translation_observable_rotation_deg_;
  double extrinsic_translation_observable_travel_;
  int extrinsic_min_motion_pairs_;
  double extrinsic_residual_threshold_;
  double extrinsic_stable_yaw_deg_;
  double extrinsic_stable_translation_;
  int extrinsic_stable_cycles_;
  int control_extrinsic_activate_stable_cycles_;
  int control_extrinsic_replace_stable_cycles_;
  double control_extrinsic_replace_yaw_deg_;
  double control_extrinsic_replace_translation_;
  double extrinsic_initial_yaw_deg_;
  double extrinsic_initial_tx_;
  double extrinsic_initial_ty_;
  double prior_validation_min_travel_;
  double prior_validation_yaw_deg_;
  double prior_validation_translation_;
  double prior_validation_residual_scale_;
  double extrinsic_save_interval_sec_;

  bool print_device_status_;
  double smart_status_log_period_;
  bool enable_terminal_control_;
  bool enable_csv_logging_;
  bool enable_console_debug_logging_;
  int terminal_input_fd_;
  bool owns_terminal_input_fd_;

  HANDLE stream_handle_;
  std::unique_ptr<FastOdomTcpReceiver> fast_odom_receiver_;
  std::thread terminal_input_thread_;

  bool sdk_initialized_;
  bool logged_in_;
  bool stream_connected_;
  bool fast_odom_switch_on_;
  bool stop_sent_;
  int algo_restart_count_;
  bool waiting_localization_logged_;
  bool waiting_control_pose_logged_;
  bool waiting_running_logged_;
  bool waiting_calibration_logged_;
  bool using_visual_control_;

  std::atomic<bool> algorithm_start_sent_;
  std::atomic<bool> calibration_collecting_enabled_;
  std::atomic<bool> shutdown_done_;
  std::atomic<bool> terminal_input_thread_running_;
  std::atomic<double> initializing_since_sec_;
  std::atomic<double> last_calibration_motion_rx_sec_;
  std::atomic<double> last_fast_raw_rx_sec_;
  std::atomic<double> last_stream_raw_rx_sec_;

  uint64_t command_seq_;
  std::mutex command_seq_mutex_;
  CommandPlanExecutor command_plan_executor_;

  double sdk_login_time_;
  double last_start_try_time_;
  double last_stop_try_time_;
  double last_algo_restart_time_;
  double last_fast_odom_switch_try_time_;
  double last_smart_status_log_time_;
  double last_calibration_trace_log_time_;
  double last_extrinsic_save_time_;
  double last_baton_pose_log_time_;
  double last_wheel_odom_log_time_;

  mutable std::mutex control_extrinsic_mutex_;
  ControlExtrinsicState control_extrinsic_state_;
  LoadedPriorExtrinsicState loaded_prior_extrinsic_state_;
  std::mutex log_state_mutex_;
  AsyncFileLogger async_file_logger_;

  std::atomic<bool> has_state_frame_;
  std::atomic<bool> got_stream_pose_;
  std::atomic<bool> got_fast_pose_;
  std::atomic<int> system_state_;
  ExtrinsicCalibrator extrinsic_calibrator_;
  PoseTracker pose_tracker_;
};

}  // namespace baton_mini_use_demo

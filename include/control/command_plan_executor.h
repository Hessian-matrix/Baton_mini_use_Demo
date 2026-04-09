#pragma once

#include <atomic>
#include <mutex>

#include "parsing/terminal_command_parser.h"
#include "tracking/pose_tracker.h"

namespace baton_mini_use_demo {

struct ActiveCommandStep {
  TerminalCommand command;
  int pose_source;
  bool is_rotation;
  bool completion_zone_entered;
  double rotation_direction_sign;
  double target_rotation_rad;
  double accumulated_rotation_rad;
  double last_rotation_yaw;
  double best_distance_to_target;
  double start_x;
  double start_y;
  double target_x;
  double target_y;
  double start_yaw;
  double dir_x;
  double dir_y;
  double target_yaw;
  double started_at_sec;
  double no_progress_watch_start_sec;
  int reach_confirm_count;
  int rebound_confirm_count;
};

class CommandPlanExecutor {
public:
  CommandPlanExecutor();

  void enqueue(const TerminalCommandSequence& cmd_sequence);
  void restorePending(const TerminalCommandSequence& cmd_sequence);
  bool tryTakePending(TerminalCommandSequence& cmd_sequence);

  bool hasActiveCommand() const;
  const ActiveCommandStep& activeCommand() const;
  ActiveCommandStep& activeCommand();
  const TerminalCommandSequence& activeSequence() const;
  size_t activeCommandIndex() const;
  int activePoseSource() const;

  bool startPlan(const TerminalCommandSequence& cmd_sequence,
                 const PoseState& pose,
                 int pose_source,
                 double min_linear_command_distance,
                 bool interrupted);
  bool activateNextStep(const PoseState& pose, double min_linear_command_distance);
  void clearActivePlan();

private:
  bool activateCommandStep(const PoseState& pose,
                           size_t command_index,
                           double min_linear_command_distance,
                           bool interrupted);

private:
  mutable std::mutex pending_mutex_;
  TerminalCommandSequence pending_sequence_;
  bool has_pending_sequence_;
  TerminalCommandSequence active_sequence_;
  size_t active_command_index_;
  int active_pose_source_;
  ActiveCommandStep active_command_;
  std::atomic<bool> has_active_command_;
};

}  // namespace baton_mini_use_demo

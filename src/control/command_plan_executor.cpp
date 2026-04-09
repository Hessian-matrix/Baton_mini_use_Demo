#include "control/command_plan_executor.h"

#include <cmath>
#include <limits>

#include "io/ros_interface.h"
#include "math/planar_math.h"

namespace baton_mini_use_demo {

CommandPlanExecutor::CommandPlanExecutor()
    : has_pending_sequence_(false),
      active_command_index_(0),
      active_pose_source_(kPoseSourceNone),
      has_active_command_(false) {}

void CommandPlanExecutor::enqueue(const TerminalCommandSequence& cmd_sequence) {
  restorePending(cmd_sequence);

  const std::string command_text = terminalCommandSequenceText(cmd_sequence);
  ROS_IO::info("[baton_mini_use_demo] command queued #%llu (%zu step%s): %s",
               static_cast<unsigned long long>(cmd_sequence.seq),
               cmd_sequence.commands.size(),
               cmd_sequence.commands.size() > 1 ? "s" : "",
               command_text.c_str());
}

void CommandPlanExecutor::restorePending(const TerminalCommandSequence& cmd_sequence) {
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_sequence_ = cmd_sequence;
    has_pending_sequence_ = true;
  }
}

bool CommandPlanExecutor::tryTakePending(TerminalCommandSequence& cmd_sequence) {
  std::lock_guard<std::mutex> lock(pending_mutex_);
  if (!has_pending_sequence_) {
    return false;
  }
  cmd_sequence = pending_sequence_;
  has_pending_sequence_ = false;
  return true;
}

bool CommandPlanExecutor::hasActiveCommand() const { return has_active_command_.load(); }

const ActiveCommandStep& CommandPlanExecutor::activeCommand() const { return active_command_; }

ActiveCommandStep& CommandPlanExecutor::activeCommand() { return active_command_; }

const TerminalCommandSequence& CommandPlanExecutor::activeSequence() const { return active_sequence_; }

size_t CommandPlanExecutor::activeCommandIndex() const { return active_command_index_; }

int CommandPlanExecutor::activePoseSource() const { return active_pose_source_; }

bool CommandPlanExecutor::startPlan(const TerminalCommandSequence& cmd_sequence,
                                    const PoseState& pose,
                                    int pose_source,
                                    double min_linear_command_distance,
                                    bool interrupted) {
  if (interrupted && !active_sequence_.commands.empty()) {
    ROS_IO::warn("[baton_mini_use_demo] command interrupted #%llu at step %zu/%zu by new command #%llu",
                 static_cast<unsigned long long>(active_sequence_.seq),
                 active_command_index_ + 1,
                 active_sequence_.commands.size(),
                 static_cast<unsigned long long>(cmd_sequence.seq));
  }

  active_sequence_ = cmd_sequence;
  active_command_index_ = 0;
  active_pose_source_ = pose_source;
  if (activateCommandStep(pose, 0, min_linear_command_distance, interrupted)) {
    return true;
  }

  clearActivePlan();
  return false;
}

bool CommandPlanExecutor::activateNextStep(const PoseState& pose, double min_linear_command_distance) {
  if (active_sequence_.commands.empty()) {
    return false;
  }
  return activateCommandStep(pose, active_command_index_ + 1, min_linear_command_distance, false);
}

void CommandPlanExecutor::clearActivePlan() {
  active_sequence_.commands.clear();
  active_sequence_.raw_line.clear();
  active_sequence_.seq = 0;
  active_command_index_ = 0;
  active_pose_source_ = kPoseSourceNone;
  has_active_command_.store(false);
}

bool CommandPlanExecutor::activateCommandStep(const PoseState& pose,
                                              size_t command_index,
                                              double min_linear_command_distance,
                                              bool interrupted) {
  if (active_sequence_.commands.empty()) {
    return false;
  }

  const double yaw = yawFromQuaternion(pose.qx, pose.qy, pose.qz, pose.qw);
  const size_t total_steps = active_sequence_.commands.size();
  for (size_t idx = command_index; idx < total_steps; ++idx) {
    const TerminalCommand& cmd = active_sequence_.commands[idx];
    const bool is_linear =
        (cmd.type == TerminalCommandType::Ahead || cmd.type == TerminalCommandType::Back);
    if (is_linear && cmd.value < min_linear_command_distance) {
      ROS_IO::warn("[baton_mini_use_demo] skip command #%llu step %zu/%zu: %.3fm < min_linear_command_distance %.3fm",
                   static_cast<unsigned long long>(active_sequence_.seq),
                   idx + 1,
                   total_steps,
                   cmd.value,
                   min_linear_command_distance);
      continue;
    }

    ActiveCommandStep active;
    active.command = cmd;
    active.pose_source = active_pose_source_;
    active.completion_zone_entered = false;
    active.rotation_direction_sign = 0.0;
    active.target_rotation_rad = 0.0;
    active.accumulated_rotation_rad = 0.0;
    active.last_rotation_yaw = yaw;
    active.best_distance_to_target = std::numeric_limits<double>::infinity();
    active.start_x = pose.px;
    active.start_y = pose.py;
    active.target_x = pose.px;
    active.target_y = pose.py;
    active.start_yaw = yaw;
    active.target_yaw = yaw;
    active.dir_x = 0.0;
    active.dir_y = 0.0;
    active.started_at_sec = ROS_IO::nowSec();
    active.no_progress_watch_start_sec = 0.0;
    active.reach_confirm_count = 0;
    active.rebound_confirm_count = 0;
    active.is_rotation = false;

    if (is_linear) {
      const double sign = (cmd.type == TerminalCommandType::Ahead) ? 1.0 : -1.0;
      active.dir_x = sign * std::cos(yaw);
      active.dir_y = sign * std::sin(yaw);
      active.target_x = active.start_x + active.dir_x * cmd.value;
      active.target_y = active.start_y + active.dir_y * cmd.value;
    } else {
      active.is_rotation = true;
      active.rotation_direction_sign = (cmd.type == TerminalCommandType::Left) ? 1.0 : -1.0;
      active.target_rotation_rad = degToRad(cmd.value);
      active.target_yaw =
          normalizeAngleRad(yaw + active.rotation_direction_sign * active.target_rotation_rad);
    }

    active_command_index_ = idx;
    active_command_ = active;
    has_active_command_.store(true);

    const char* action = interrupted ? "interrupt->execute" : (idx == 0 ? "execute" : "continue");
    const std::string command_text = terminalCommandText(cmd);
    ROS_IO::info("[baton_mini_use_demo] command %s #%llu step %zu/%zu: %s (pose_source=%s)",
                 action,
                 static_cast<unsigned long long>(cmd.seq),
                 idx + 1,
                 total_steps,
                 command_text.c_str(),
                 poseSourceName(active.pose_source));
    if (!active.is_rotation) {
      ROS_IO::info("[baton_mini_use_demo] command #%llu step %zu/%zu target=(%.3f, %.3f) from start=(%.3f, %.3f)",
                   static_cast<unsigned long long>(cmd.seq),
                   idx + 1,
                   total_steps,
                   active.target_x,
                   active.target_y,
                   active.start_x,
                   active.start_y);
    }
    return true;
  }

  return false;
}

}  // namespace baton_mini_use_demo

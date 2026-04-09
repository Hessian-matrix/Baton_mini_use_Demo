#include "tracking/pose_tracker.h"

#include "io/ros_interface.h"

namespace baton_mini_use_demo {

const char* poseSourceName(int pose_source) {
  switch (pose_source) {
    case kPoseSourceWheelOdom:
      return "wheel_odom";
    case kPoseSourceBatonBase:
      return "baton_base";
    case kPoseSourceStreamRaw:
      return "stream_raw";
    case kPoseSourceFastOdomRaw:
      return "fast_odom_raw";
    default:
      return "none";
  }
}

PoseTracker::PoseTracker()
    : preferred_source_(kPoseSourceWheelOdom),
      stale_timeout_sec_(0.0),
      wheel_slot_(),
      baton_base_slot_(),
      has_control_pose_(false),
      current_source_(kPoseSourceNone),
      locked_source_(kPoseSourceNone),
      control_rx_time_sec_(0.0) {
  wheel_slot_.valid = false;
  wheel_slot_.rx_time_sec = 0.0;
  baton_base_slot_.valid = false;
  baton_base_slot_.rx_time_sec = 0.0;
}

void PoseTracker::setPreferredSource(int pose_source) {
  std::lock_guard<std::mutex> lock(mutex_);
  preferred_source_ = pose_source;
}

void PoseTracker::setSourceStaleTimeout(double timeout_sec) {
  std::lock_guard<std::mutex> lock(mutex_);
  stale_timeout_sec_ = timeout_sec;
}

PoseUpdateInfo PoseTracker::update(const PoseState& pose, int pose_source) {
  PoseUpdateInfo info;
  info.accepted = false;
  info.first_control_pose = false;
  info.switched_control_source = false;
  info.control_source = kPoseSourceNone;

  const double now_sec = ROS_IO::nowSec();

  std::lock_guard<std::mutex> lock(mutex_);
  PoseSlot* slot = slotFor(pose_source);
  if (!slot) {
    return info;
  }

  slot->valid = true;
  slot->pose = pose;
  slot->rx_time_sec = now_sec;

  const bool had_control_pose = has_control_pose_;
  const int previous_source = current_source_;

  if (locked_source_ != kPoseSourceNone) {
    info.control_source = locked_source_;
    if (pose_source != locked_source_) {
      return info;
    }

    current_source_ = locked_source_;
    control_pose_ = pose;
    control_rx_time_sec_ = now_sec;
    has_control_pose_ = true;
    info.accepted = true;
    info.first_control_pose = !had_control_pose;
    return info;
  }

  int selected_source = kPoseSourceNone;
  const PoseSlot* selected_slot = pickSourceLocked(selected_source, true, now_sec);
  if (!selected_slot) {
    has_control_pose_ = false;
    current_source_ = kPoseSourceNone;
    control_rx_time_sec_ = 0.0;
    info.control_source = kPoseSourceNone;
    return info;
  }

  current_source_ = selected_source;
  control_pose_ = selected_slot->pose;
  control_rx_time_sec_ = selected_slot->rx_time_sec;
  has_control_pose_ = true;
  info.accepted = (pose_source == selected_source);
  info.first_control_pose = !had_control_pose;
  info.switched_control_source =
      had_control_pose && previous_source != kPoseSourceNone && previous_source != selected_source;
  info.control_source = selected_source;
  return info;
}

bool PoseTracker::hasAnyPose() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const double now_sec = ROS_IO::nowSec();
  return slotUsableLocked(&wheel_slot_, now_sec) || slotUsableLocked(&baton_base_slot_, now_sec) ||
         has_control_pose_;
}

bool PoseTracker::hasPoseFromSource(int pose_source) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const PoseSlot* slot = slotFor(pose_source);
  return slotUsableLocked(slot, ROS_IO::nowSec());
}

bool PoseTracker::getCurrentControlPose(PoseState& pose, int& pose_source) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!has_control_pose_) {
    return false;
  }
  pose = control_pose_;
  pose_source = (locked_source_ != kPoseSourceNone) ? locked_source_ : current_source_;
  return pose_source != kPoseSourceNone;
}

bool PoseTracker::lockPoseForCommand(PoseState& pose, int& pose_source) {
  std::lock_guard<std::mutex> lock(mutex_);

  int selected_source = kPoseSourceNone;
  const double now_sec = ROS_IO::nowSec();
  const PoseSlot* selected_slot = pickSourceLocked(selected_source, true, now_sec);
  if (!selected_slot) {
    return false;
  }

  locked_source_ = selected_source;
  current_source_ = selected_source;
  control_pose_ = selected_slot->pose;
  control_rx_time_sec_ = selected_slot->rx_time_sec;
  has_control_pose_ = true;

  pose = control_pose_;
  pose_source = selected_source;
  return true;
}

void PoseTracker::unlockPoseSource() {
  std::lock_guard<std::mutex> lock(mutex_);
  locked_source_ = kPoseSourceNone;

  int selected_source = kPoseSourceNone;
  const double now_sec = ROS_IO::nowSec();
  const PoseSlot* selected_slot = pickSourceLocked(selected_source, true, now_sec);
  if (!selected_slot) {
    return;
  }

  current_source_ = selected_source;
  control_pose_ = selected_slot->pose;
  control_rx_time_sec_ = selected_slot->rx_time_sec;
  has_control_pose_ = true;
}

double PoseTracker::lastControlRxTimeSec() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return control_rx_time_sec_;
}

PoseTracker::PoseSlot* PoseTracker::slotFor(int pose_source) {
  switch (pose_source) {
    case kPoseSourceWheelOdom:
      return &wheel_slot_;
    case kPoseSourceBatonBase:
      return &baton_base_slot_;
    default:
      return nullptr;
  }
}

const PoseTracker::PoseSlot* PoseTracker::slotFor(int pose_source) const {
  switch (pose_source) {
    case kPoseSourceWheelOdom:
      return &wheel_slot_;
    case kPoseSourceBatonBase:
      return &baton_base_slot_;
    default:
      return nullptr;
  }
}

bool PoseTracker::slotUsableLocked(const PoseSlot* slot, double now_sec) const {
  if (!slot || !slot->valid) {
    return false;
  }
  if (stale_timeout_sec_ <= 0.0 || slot->rx_time_sec <= 0.0) {
    return true;
  }
  return (now_sec - slot->rx_time_sec) <= stale_timeout_sec_;
}

const PoseTracker::PoseSlot* PoseTracker::pickSourceLocked(int& pose_source,
                                                           bool allow_fallback,
                                                           double now_sec) const {
  const PoseSlot* preferred_slot = slotFor(preferred_source_);
  if (slotUsableLocked(preferred_slot, now_sec)) {
    pose_source = preferred_source_;
    return preferred_slot;
  }

  if (current_source_ != kPoseSourceNone) {
    const PoseSlot* current_slot = slotFor(current_source_);
    if (slotUsableLocked(current_slot, now_sec)) {
      pose_source = current_source_;
      return current_slot;
    }
  }

  if (!allow_fallback) {
    pose_source = kPoseSourceNone;
    return nullptr;
  }

  if (preferred_source_ == kPoseSourceBatonBase && slotUsableLocked(&wheel_slot_, now_sec)) {
    pose_source = kPoseSourceWheelOdom;
    return &wheel_slot_;
  }

  pose_source = kPoseSourceNone;
  return nullptr;
}

}  // namespace baton_mini_use_demo

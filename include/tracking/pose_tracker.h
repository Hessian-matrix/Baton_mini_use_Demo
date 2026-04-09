#pragma once

#include <mutex>

namespace baton_mini_use_demo {

enum PoseSource {
  kPoseSourceNone = 0,
  kPoseSourceWheelOdom = 1,
  kPoseSourceBatonBase = 2,
  kPoseSourceStreamRaw = 101,
  kPoseSourceFastOdomRaw = 102,
};

const char* poseSourceName(int pose_source);

struct PoseState {
  double px;
  double py;
  double pz;
  double qx;
  double qy;
  double qz;
  double qw;
  double lx;
  double ly;
  double lz;
  double ax;
  double ay;
  double az;
  double stamp_sec;
};

struct PoseUpdateInfo {
  bool accepted;
  bool first_control_pose;
  bool switched_control_source;
  int control_source;
};

class PoseTracker {
public:
  PoseTracker();

  void setPreferredSource(int pose_source);
  void setSourceStaleTimeout(double timeout_sec);

  PoseUpdateInfo update(const PoseState& pose, int pose_source);

  bool hasAnyPose() const;
  bool hasPoseFromSource(int pose_source) const;
  bool getCurrentControlPose(PoseState& pose, int& pose_source) const;
  bool lockPoseForCommand(PoseState& pose, int& pose_source);
  void unlockPoseSource();
  double lastControlRxTimeSec() const;

private:
  struct PoseSlot {
    bool valid;
    PoseState pose;
    double rx_time_sec;
  };

  PoseSlot* slotFor(int pose_source);
  const PoseSlot* slotFor(int pose_source) const;
  bool slotUsableLocked(const PoseSlot* slot, double now_sec) const;
  const PoseSlot* pickSourceLocked(int& pose_source,
                                   bool allow_fallback,
                                   double now_sec) const;

private:
  mutable std::mutex mutex_;
  int preferred_source_;
  double stale_timeout_sec_;
  PoseSlot wheel_slot_;
  PoseSlot baton_base_slot_;
  bool has_control_pose_;
  int current_source_;
  int locked_source_;
  PoseState control_pose_;
  double control_rx_time_sec_;
};

}  // namespace baton_mini_use_demo

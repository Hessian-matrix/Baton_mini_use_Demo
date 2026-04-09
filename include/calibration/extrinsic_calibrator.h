#pragma once

#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "tracking/pose_tracker.h"

namespace baton_mini_use_demo {

struct ExtrinsicCalibrationState {
  bool prior_loaded;
  bool converged;
  double yaw_rad;
  double tx;
  double ty;
  double residual;
  int matched_samples;
  int motion_pairs;
  double travel_distance;
  double total_rotation_deg;
  int stable_cycles;
  double last_update_time_sec;
};

class ExtrinsicCalibrator {
public:
  ExtrinsicCalibrator();

  void configure(size_t max_samples,
                 double solve_interval_sec,
                 double match_time_tolerance_sec,
                 double min_pair_translation_m,
                 double min_pair_rotation_deg,
                 double translation_observable_rotation_deg,
                 double translation_observable_travel_m,
                 int min_motion_pairs,
                 double residual_threshold_m,
                 double stable_yaw_deg,
                 double stable_translation_m,
                 int stable_cycles_required,
                 double initial_yaw_deg,
                 double initial_tx,
                 double initial_ty);

  bool loadPrior(const std::string& file_path, std::string& err_msg);
  void addWheelSample(const PoseState& pose, double rx_time_sec);
  void addBatonSample(const PoseState& pose, double rx_time_sec);

  bool isConverged() const;
  ExtrinsicCalibrationState state() const;

private:
  struct TimedPose2D {
    double rx_sec;
    double x;
    double y;
    double yaw;
  };

  struct MatchedSample {
    TimedPose2D wheel;
    TimedPose2D baton;
  };

  struct RelativeMotion {
    double tx_a;
    double ty_a;
    double yaw_a;
    double tx_b;
    double ty_b;
    double yaw_b;
  };

  struct Estimate {
    double yaw_rad;
    double tx;
    double ty;
    double residual;
  };

  void addSampleLocked(std::deque<TimedPose2D>& samples,
                       const PoseState& pose,
                       double rx_time_sec);
  void trimSamplesLocked(std::deque<TimedPose2D>& samples) const;
  size_t selectSampleDropIndexLocked(const std::deque<TimedPose2D>& samples) const;
  double sampleQualityScoreLocked(const std::deque<TimedPose2D>& samples, size_t index) const;

  void maybeSolveLocked(double now_sec);
  void buildMatchedSamplesLocked(std::vector<MatchedSample>& matched) const;
  void buildRelativeMotionsLocked(const std::vector<MatchedSample>& matched,
                                  std::vector<RelativeMotion>& motions,
                                  double& travel_distance,
                                  double& total_rotation_deg) const;
  bool solveLocked(const std::vector<RelativeMotion>& motions,
                   bool allow_translation_update,
                   Estimate& estimate) const;
  Estimate evaluateYawCandidateLocked(const std::vector<RelativeMotion>& motions,
                                      double yaw_candidate,
                                      bool allow_translation_update) const;

private:
  mutable std::mutex mutex_;
  size_t max_samples_;
  double solve_interval_sec_;
  double match_time_tolerance_sec_;
  double min_pair_translation_m_;
  double min_pair_rotation_rad_;
  double translation_observable_rotation_rad_;
  double translation_observable_travel_m_;
  int min_motion_pairs_;
  double residual_threshold_m_;
  double stable_yaw_rad_;
  double stable_translation_m_;
  int stable_cycles_required_;
  double regularization_weight_;
  double yaw_regularization_weight_;

  bool prior_loaded_;
  bool converged_;
  int stable_cycles_;
  bool has_last_solve_;
  double last_solve_time_;
  double last_update_time_;
  Estimate estimate_;
  Estimate last_solve_estimate_;
  int matched_samples_;
  int motion_pairs_;
  double travel_distance_;
  double total_rotation_deg_;
  std::deque<TimedPose2D> wheel_samples_;
  std::deque<TimedPose2D> baton_samples_;
};

}  // namespace baton_mini_use_demo

#include "calibration/extrinsic_calibrator.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>

#include "math/planar_math.h"

namespace baton_mini_use_demo {

namespace {

double clamp01(double value) {
  return std::max(0.0, std::min(1.0, value));
}

double pointToSegmentDistance(double px,
                              double py,
                              double ax,
                              double ay,
                              double bx,
                              double by) {
  const double abx = bx - ax;
  const double aby = by - ay;
  const double apx = px - ax;
  const double apy = py - ay;
  const double ab_norm_sq = abx * abx + aby * aby;
  if (ab_norm_sq <= 1e-12) {
    return std::hypot(apx, apy);
  }
  const double t = clamp01((apx * abx + apy * aby) / ab_norm_sq);
  const double proj_x = ax + t * abx;
  const double proj_y = ay + t * aby;
  return std::hypot(px - proj_x, py - proj_y);
}

double interpolateAngle(double yaw0, double yaw1, double alpha) {
  return normalizeAngleRad(yaw0 + clamp01(alpha) * normalizeAngleRad(yaw1 - yaw0));
}

}  // namespace

ExtrinsicCalibrator::ExtrinsicCalibrator()
    : max_samples_(400),
      solve_interval_sec_(0.5),
      match_time_tolerance_sec_(0.06),
      min_pair_translation_m_(0.04),
      min_pair_rotation_rad_(degToRad(3.0)),
      translation_observable_rotation_rad_(degToRad(10.0)),
      translation_observable_travel_m_(0.08),
      min_motion_pairs_(8),
      residual_threshold_m_(0.05),
      stable_yaw_rad_(degToRad(1.5)),
      stable_translation_m_(0.03),
      stable_cycles_required_(3),
      regularization_weight_(1e-2),
      yaw_regularization_weight_(1e-2),
      prior_loaded_(false),
      converged_(false),
      stable_cycles_(0),
      has_last_solve_(false),
      last_solve_time_(0.0),
      last_update_time_(0.0),
      estimate_(),
      last_solve_estimate_(),
      matched_samples_(0),
      motion_pairs_(0),
      travel_distance_(0.0),
      total_rotation_deg_(0.0) {
  estimate_.yaw_rad = degToRad(90.0);
  estimate_.tx = 0.0;
  estimate_.ty = 0.0;
  estimate_.residual = std::numeric_limits<double>::infinity();
  last_solve_estimate_ = estimate_;
}

void ExtrinsicCalibrator::configure(size_t max_samples,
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
                                    double initial_ty) {
  std::lock_guard<std::mutex> lock(mutex_);
  max_samples_ = std::max<size_t>(50, max_samples);
  solve_interval_sec_ = std::max(0.05, solve_interval_sec);
  match_time_tolerance_sec_ = std::max(0.01, match_time_tolerance_sec);
  min_pair_translation_m_ = std::max(0.0, min_pair_translation_m);
  min_pair_rotation_rad_ = std::max(0.0, degToRad(min_pair_rotation_deg));
  translation_observable_rotation_rad_ =
      std::max(0.0, degToRad(translation_observable_rotation_deg));
  translation_observable_travel_m_ = std::max(0.0, translation_observable_travel_m);
  min_motion_pairs_ = std::max(1, min_motion_pairs);
  residual_threshold_m_ = std::max(1e-4, residual_threshold_m);
  stable_yaw_rad_ = std::max(degToRad(0.1), degToRad(stable_yaw_deg));
  stable_translation_m_ = std::max(1e-4, stable_translation_m);
  stable_cycles_required_ = std::max(1, stable_cycles_required);

  estimate_.yaw_rad = degToRad(initial_yaw_deg);
  estimate_.tx = initial_tx;
  estimate_.ty = initial_ty;
  estimate_.residual = std::numeric_limits<double>::infinity();
  last_solve_estimate_ = estimate_;
  prior_loaded_ = false;
  converged_ = false;
  stable_cycles_ = 0;
  has_last_solve_ = false;
  last_solve_time_ = 0.0;
  last_update_time_ = 0.0;
  matched_samples_ = 0;
  motion_pairs_ = 0;
  travel_distance_ = 0.0;
  total_rotation_deg_ = 0.0;
  wheel_samples_.clear();
  baton_samples_.clear();
}

bool ExtrinsicCalibrator::loadPrior(const std::string& file_path, std::string& err_msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::ifstream input(file_path.c_str());
  if (!input.is_open()) {
    err_msg = "prior file not found";
    return false;
  }

  double yaw_rad = 0.0;
  double tx = 0.0;
  double ty = 0.0;
  double residual = std::numeric_limits<double>::infinity();
  bool has_yaw = false;
  bool has_tx = false;
  bool has_ty = false;

  std::string key;
  while (input >> key) {
    if (key[0] == '#') {
      std::string skip;
      std::getline(input, skip);
      continue;
    }

    if (key == "yaw_rad") {
      input >> yaw_rad;
      has_yaw = true;
    } else if (key == "tx") {
      input >> tx;
      has_tx = true;
    } else if (key == "ty") {
      input >> ty;
      has_ty = true;
    } else if (key == "residual") {
      input >> residual;
    } else {
      std::string skip;
      std::getline(input, skip);
    }
  }

  if (!has_yaw || !has_tx || !has_ty) {
    err_msg = "prior file missing yaw_rad/tx/ty";
    return false;
  }

  estimate_.yaw_rad = normalizeAngleRad(yaw_rad);
  estimate_.tx = tx;
  estimate_.ty = ty;
  estimate_.residual = residual;
  last_solve_estimate_ = estimate_;
  prior_loaded_ = true;
  converged_ = false;
  stable_cycles_ = 0;
  has_last_solve_ = false;
  last_update_time_ = 0.0;
  err_msg.clear();
  return true;
}

void ExtrinsicCalibrator::addWheelSample(const PoseState& pose, double rx_time_sec) {
  std::lock_guard<std::mutex> lock(mutex_);
  addSampleLocked(wheel_samples_, pose, rx_time_sec);
  maybeSolveLocked(rx_time_sec);
}

void ExtrinsicCalibrator::addBatonSample(const PoseState& pose, double rx_time_sec) {
  std::lock_guard<std::mutex> lock(mutex_);
  addSampleLocked(baton_samples_, pose, rx_time_sec);
  maybeSolveLocked(rx_time_sec);
}

bool ExtrinsicCalibrator::isConverged() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return converged_;
}

ExtrinsicCalibrationState ExtrinsicCalibrator::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  ExtrinsicCalibrationState state;
  state.prior_loaded = prior_loaded_;
  state.converged = converged_;
  state.yaw_rad = estimate_.yaw_rad;
  state.tx = estimate_.tx;
  state.ty = estimate_.ty;
  state.residual = estimate_.residual;
  state.matched_samples = matched_samples_;
  state.motion_pairs = motion_pairs_;
  state.travel_distance = travel_distance_;
  state.total_rotation_deg = total_rotation_deg_;
  state.stable_cycles = stable_cycles_;
  state.last_update_time_sec = last_update_time_;
  return state;
}

void ExtrinsicCalibrator::addSampleLocked(std::deque<TimedPose2D>& samples,
                                          const PoseState& pose,
                                          double rx_time_sec) {
  TimedPose2D sample;
  sample.rx_sec = rx_time_sec > 0.0 ? rx_time_sec : pose.stamp_sec;
  sample.x = pose.px;
  sample.y = pose.py;
  sample.yaw = yawFromQuaternion(pose.qx, pose.qy, pose.qz, pose.qw);
  samples.push_back(sample);
  trimSamplesLocked(samples);
}

void ExtrinsicCalibrator::trimSamplesLocked(std::deque<TimedPose2D>& samples) const {
  while (samples.size() > max_samples_) {
    const size_t drop_index = selectSampleDropIndexLocked(samples);
    samples.erase(samples.begin() + static_cast<std::deque<TimedPose2D>::difference_type>(drop_index));
  }
}

size_t ExtrinsicCalibrator::selectSampleDropIndexLocked(const std::deque<TimedPose2D>& samples) const {
  if (samples.size() <= 2) {
    return 0;
  }

  size_t best_index = 1;
  double best_score = sampleQualityScoreLocked(samples, best_index);
  for (size_t i = 2; i + 1 < samples.size(); ++i) {
    const double score = sampleQualityScoreLocked(samples, i);
    if (score < best_score) {
      best_score = score;
      best_index = i;
    }
  }
  return best_index;
}

double ExtrinsicCalibrator::sampleQualityScoreLocked(const std::deque<TimedPose2D>& samples,
                                                     size_t index) const {
  if (index == 0 || index + 1 >= samples.size()) {
    return std::numeric_limits<double>::infinity();
  }

  const TimedPose2D& prev = samples[index - 1];
  const TimedPose2D& cur = samples[index];
  const TimedPose2D& next = samples[index + 1];

  const double trans_prev = std::hypot(cur.x - prev.x, cur.y - prev.y);
  const double trans_next = std::hypot(next.x - cur.x, next.y - cur.y);
  const double rot_prev = std::fabs(normalizeAngleRad(cur.yaw - prev.yaw));
  const double rot_next = std::fabs(normalizeAngleRad(next.yaw - cur.yaw));
  const double spatial_fit = pointToSegmentDistance(cur.x, cur.y, prev.x, prev.y, next.x, next.y);

  double yaw_alpha = 0.5;
  const double time_span = next.rx_sec - prev.rx_sec;
  if (time_span > 1e-6) {
    yaw_alpha = clamp01((cur.rx_sec - prev.rx_sec) / time_span);
  }
  const double interpolated_yaw = interpolateAngle(prev.yaw, next.yaw, yaw_alpha);
  const double yaw_fit = std::fabs(normalizeAngleRad(cur.yaw - interpolated_yaw));

  const double motion_scale = std::max(1e-4, min_pair_translation_m_);
  const double rotation_scale = std::max(degToRad(0.5), min_pair_rotation_rad_);
  const double solve_time_scale = std::max(0.05, solve_interval_sec_);

  const double normalized_local_motion = (trans_prev + trans_next) / motion_scale;
  const double normalized_local_rotation = (rot_prev + rot_next) / rotation_scale;
  const double normalized_spatial_fit = spatial_fit / motion_scale;
  const double normalized_yaw_fit = yaw_fit / rotation_scale;
  const double normalized_time = std::max(0.0, time_span) / solve_time_scale;

  return normalized_local_motion + 0.75 * normalized_local_rotation +
         2.0 * normalized_spatial_fit + 1.5 * normalized_yaw_fit + 0.1 * normalized_time;
}

void ExtrinsicCalibrator::maybeSolveLocked(double now_sec) {
  if (now_sec <= 0.0) {
    return;
  }
  if (last_solve_time_ > 0.0 && (now_sec - last_solve_time_) < solve_interval_sec_) {
    return;
  }
  last_solve_time_ = now_sec;

  std::vector<MatchedSample> matched;
  buildMatchedSamplesLocked(matched);
  matched_samples_ = static_cast<int>(matched.size());

  std::vector<RelativeMotion> motions;
  double travel_distance = 0.0;
  double total_rotation_deg = 0.0;
  buildRelativeMotionsLocked(matched, motions, travel_distance, total_rotation_deg);
  motion_pairs_ = static_cast<int>(motions.size());
  travel_distance_ = travel_distance;
  total_rotation_deg_ = total_rotation_deg;

  if (motion_pairs_ < min_motion_pairs_) {
    return;
  }

  const bool allow_translation_update =
      std::fabs(degToRad(total_rotation_deg_)) >= translation_observable_rotation_rad_ &&
      travel_distance_ >= translation_observable_travel_m_;
  Estimate solved = estimate_;
  if (!solveLocked(motions, allow_translation_update, solved)) {
    return;
  }

  const double yaw_delta =
      std::fabs(normalizeAngleRad(solved.yaw_rad - last_solve_estimate_.yaw_rad));
  const double tx_delta = std::fabs(solved.tx - last_solve_estimate_.tx);
  const double ty_delta = std::fabs(solved.ty - last_solve_estimate_.ty);
  const bool stable = has_last_solve_ && yaw_delta <= stable_yaw_rad_ &&
                      tx_delta <= stable_translation_m_ && ty_delta <= stable_translation_m_ &&
                      solved.residual <= residual_threshold_m_;
  if (stable) {
    ++stable_cycles_;
  } else {
    stable_cycles_ = 0;
  }

  if (!converged_ && stable_cycles_ >= stable_cycles_required_) {
    converged_ = true;
  }

  const bool changed = !has_last_solve_ || yaw_delta > degToRad(0.05) || tx_delta > 1e-3 ||
                       ty_delta > 1e-3 ||
                       std::fabs(solved.residual - estimate_.residual) > 1e-4;
  estimate_ = solved;
  last_solve_estimate_ = solved;
  has_last_solve_ = true;
  if (changed) {
    last_update_time_ = now_sec;
  }
}

void ExtrinsicCalibrator::buildMatchedSamplesLocked(std::vector<MatchedSample>& matched) const {
  matched.clear();
  if (wheel_samples_.empty() || baton_samples_.empty()) {
    return;
  }

  size_t wheel_index = 0;
  for (size_t baton_index = 0; baton_index < baton_samples_.size(); ++baton_index) {
    const TimedPose2D& baton = baton_samples_[baton_index];
    while (wheel_index + 1 < wheel_samples_.size() &&
           wheel_samples_[wheel_index + 1].rx_sec <= baton.rx_sec) {
      ++wheel_index;
    }

    size_t best_index = wheel_index;
    double best_dt = std::fabs(wheel_samples_[best_index].rx_sec - baton.rx_sec);
    if (wheel_index + 1 < wheel_samples_.size()) {
      const double next_dt = std::fabs(wheel_samples_[wheel_index + 1].rx_sec - baton.rx_sec);
      if (next_dt < best_dt) {
        best_dt = next_dt;
        best_index = wheel_index + 1;
      }
    }

    if (best_dt > match_time_tolerance_sec_) {
      continue;
    }

    MatchedSample sample;
    sample.wheel = wheel_samples_[best_index];
    sample.baton = baton;
    matched.push_back(sample);
  }
}

void ExtrinsicCalibrator::buildRelativeMotionsLocked(const std::vector<MatchedSample>& matched,
                                                     std::vector<RelativeMotion>& motions,
                                                     double& travel_distance,
                                                     double& total_rotation_deg) const {
  motions.clear();
  travel_distance = 0.0;
  total_rotation_deg = 0.0;

  if (matched.size() < 2) {
    return;
  }

  for (size_t i = 1; i < matched.size(); ++i) {
    const double dx = matched[i].wheel.x - matched[i - 1].wheel.x;
    const double dy = matched[i].wheel.y - matched[i - 1].wheel.y;
    travel_distance += std::hypot(dx, dy);
    total_rotation_deg +=
        std::fabs(radToDeg(normalizeAngleRad(matched[i].wheel.yaw - matched[i - 1].wheel.yaw)));
  }

  for (size_t i = 0; i + 1 < matched.size(); ++i) {
    for (size_t j = i + 1; j < matched.size(); ++j) {
      double tx_a = 0.0;
      double ty_a = 0.0;
      inverseRotate2D(matched[i].wheel.yaw,
                      matched[j].wheel.x - matched[i].wheel.x,
                      matched[j].wheel.y - matched[i].wheel.y,
                      tx_a,
                      ty_a);
      const double yaw_a = normalizeAngleRad(matched[j].wheel.yaw - matched[i].wheel.yaw);

      double tx_b = 0.0;
      double ty_b = 0.0;
      inverseRotate2D(matched[i].baton.yaw,
                      matched[j].baton.x - matched[i].baton.x,
                      matched[j].baton.y - matched[i].baton.y,
                      tx_b,
                      ty_b);
      const double yaw_b = normalizeAngleRad(matched[j].baton.yaw - matched[i].baton.yaw);

      const bool enough_translation =
          std::max(translationNorm(tx_a, ty_a), translationNorm(tx_b, ty_b)) >=
          min_pair_translation_m_;
      const bool enough_rotation =
          std::max(std::fabs(yaw_a), std::fabs(yaw_b)) >= min_pair_rotation_rad_;
      if (!enough_translation && !enough_rotation) {
        continue;
      }

      RelativeMotion motion;
      motion.tx_a = tx_a;
      motion.ty_a = ty_a;
      motion.yaw_a = yaw_a;
      motion.tx_b = tx_b;
      motion.ty_b = ty_b;
      motion.yaw_b = yaw_b;
      motions.push_back(motion);
      break;
    }
  }
}

bool ExtrinsicCalibrator::solveLocked(const std::vector<RelativeMotion>& motions,
                                      bool allow_translation_update,
                                      Estimate& estimate) const {
  if (motions.empty()) {
    return false;
  }

  double best_yaw = 0.0;
  Estimate best_estimate = evaluateYawCandidateLocked(motions, -kPi, allow_translation_update);
  double best_residual = best_estimate.residual;

  for (double yaw = -kPi; yaw <= kPi; yaw += degToRad(2.0)) {
    const Estimate candidate = evaluateYawCandidateLocked(motions, yaw, allow_translation_update);
    if (candidate.residual < best_residual) {
      best_residual = candidate.residual;
      best_yaw = yaw;
      best_estimate = candidate;
    }
  }

  double refine_center = has_last_solve_ ? last_solve_estimate_.yaw_rad : best_yaw;
  if (!has_last_solve_) {
    refine_center = best_yaw;
  }
  if (prior_loaded_ && !has_last_solve_) {
    refine_center = estimate_.yaw_rad;
  }

  for (double yaw = refine_center - degToRad(12.0); yaw <= refine_center + degToRad(12.0);
       yaw += degToRad(0.25)) {
    const Estimate candidate =
        evaluateYawCandidateLocked(motions, yaw, allow_translation_update);
    if (candidate.residual < best_residual) {
      best_residual = candidate.residual;
      best_estimate = candidate;
    }
  }

  estimate = best_estimate;
  estimate.yaw_rad = normalizeAngleRad(estimate.yaw_rad);
  return std::isfinite(estimate.residual);
}

ExtrinsicCalibrator::Estimate ExtrinsicCalibrator::evaluateYawCandidateLocked(
    const std::vector<RelativeMotion>& motions,
    double yaw_candidate,
    bool allow_translation_update) const {
  Estimate estimate;
  estimate.yaw_rad = yaw_candidate;
  estimate.tx = this->estimate_.tx;
  estimate.ty = this->estimate_.ty;
  estimate.residual = std::numeric_limits<double>::infinity();

  const double prior_tx = this->estimate_.tx;
  const double prior_ty = this->estimate_.ty;

  if (allow_translation_update) {
    double ata00 = regularization_weight_;
    double ata01 = 0.0;
    double ata11 = regularization_weight_;
    double atb0 = regularization_weight_ * prior_tx;
    double atb1 = regularization_weight_ * prior_ty;

    for (size_t i = 0; i < motions.size(); ++i) {
      const RelativeMotion& motion = motions[i];
      const double ca = std::cos(motion.yaw_a);
      const double sa = std::sin(motion.yaw_a);
      const double h00 = ca - 1.0;
      const double h01 = -sa;
      const double h10 = sa;
      const double h11 = ca - 1.0;

      double rbx = 0.0;
      double rby = 0.0;
      rotate2D(yaw_candidate, motion.tx_b, motion.ty_b, rbx, rby);
      const double y0 = rbx - motion.tx_a;
      const double y1 = rby - motion.ty_a;

      ata00 += h00 * h00 + h10 * h10;
      ata01 += h00 * h01 + h10 * h11;
      ata11 += h01 * h01 + h11 * h11;
      atb0 += h00 * y0 + h10 * y1;
      atb1 += h01 * y0 + h11 * y1;
    }

    const double det = ata00 * ata11 - ata01 * ata01;
    if (std::fabs(det) < 1e-9) {
      estimate.tx = prior_tx;
      estimate.ty = prior_ty;
    } else {
      estimate.tx = (ata11 * atb0 - ata01 * atb1) / det;
      estimate.ty = (ata00 * atb1 - ata01 * atb0) / det;
    }
  } else {
    estimate.tx = prior_tx;
    estimate.ty = prior_ty;
  }

  double residual_sum = 0.0;
  for (size_t i = 0; i < motions.size(); ++i) {
    const RelativeMotion& motion = motions[i];
    const double ca = std::cos(motion.yaw_a);
    const double sa = std::sin(motion.yaw_a);
    const double h00 = ca - 1.0;
    const double h01 = -sa;
    const double h10 = sa;
    const double h11 = ca - 1.0;

    double rbx = 0.0;
    double rby = 0.0;
    rotate2D(yaw_candidate, motion.tx_b, motion.ty_b, rbx, rby);
    const double y0 = rbx - motion.tx_a;
    const double y1 = rby - motion.ty_a;

    const double e0 = h00 * estimate.tx + h01 * estimate.ty - y0;
    const double e1 = h10 * estimate.tx + h11 * estimate.ty - y1;
    residual_sum += std::hypot(e0, e1);
  }

  estimate.residual = residual_sum / std::max<size_t>(1, motions.size());
  if (has_last_solve_ || prior_loaded_) {
    const double yaw_center = has_last_solve_ ? last_solve_estimate_.yaw_rad : estimate_.yaw_rad;
    estimate.residual +=
        yaw_regularization_weight_ * std::fabs(normalizeAngleRad(yaw_candidate - yaw_center));
  }
  return estimate;
}

}  // namespace baton_mini_use_demo

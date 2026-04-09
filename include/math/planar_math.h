#pragma once

#include <cmath>

namespace baton_mini_use_demo {

constexpr double kPi = 3.14159265358979323846;

inline double degToRad(double deg) { return deg * kPi / 180.0; }

inline double radToDeg(double rad) { return rad * 180.0 / kPi; }

inline double normalizeAngleRad(double value) {
  while (value > kPi) {
    value -= 2.0 * kPi;
  }
  while (value < -kPi) {
    value += 2.0 * kPi;
  }
  return value;
}

inline double yawFromQuaternion(double qx, double qy, double qz, double qw) {
  const double siny = 2.0 * (qw * qz + qx * qy);
  const double cosy = 1.0 - 2.0 * (qy * qy + qz * qz);
  return std::atan2(siny, cosy);
}

inline void rotate2D(double yaw, double x, double y, double& rx, double& ry) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  rx = c * x - s * y;
  ry = s * x + c * y;
}

inline void inverseRotate2D(double yaw, double x, double y, double& rx, double& ry) {
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  rx = c * x + s * y;
  ry = -s * x + c * y;
}

inline double translationNorm(double x, double y) { return std::hypot(x, y); }

}  // namespace baton_mini_use_demo

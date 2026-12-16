#include "vision_bot_tracking/geometry.hpp"

#include <cmath>

namespace vision_bot_tracking
{

Eigen::Vector3d pixel_to_ray(double u, double v, const Eigen::Matrix3d & K)
{
  const double x = (u - K(0, 2)) / K(0, 0);
  const double y = (v - K(1, 2)) / K(1, 1);
  return Eigen::Vector3d(x, y, 1.0).normalized();
}

double bearing_sigma(
  double pixel_sigma_px, double fx, double pos_var_m2, double typical_range_m)
{
  const double pixel_term = pixel_sigma_px / fx;
  const double pose_term_sq = pos_var_m2 / (typical_range_m * typical_range_m);
  return std::sqrt(pixel_term * pixel_term + pose_term_sq);
}

Eigen::Vector3d closest_point(
  const Eigen::Vector3d & o1, const Eigen::Vector3d & d1,
  const Eigen::Vector3d & o2, const Eigen::Vector3d & d2)
{
  // Parameters s, t of the closest points o1 + s d1 and o2 + t d2.
  const Eigen::Vector3d w0 = o1 - o2;
  const double a = d1.dot(d1), b = d1.dot(d2), c = d2.dot(d2);
  const double d = d1.dot(w0), e = d2.dot(w0);
  const double denom = a * c - b * b;
  const double s = (b * e - c * d) / denom;
  const double t = (a * e - b * d) / denom;
  return 0.5 * ((o1 + s * d1) + (o2 + t * d2));
}

}  // namespace vision_bot_tracking

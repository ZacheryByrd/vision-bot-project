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

}  // namespace vision_bot_tracking

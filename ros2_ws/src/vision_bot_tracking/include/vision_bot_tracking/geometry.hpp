// Camera and line geometry for drone bearings (spec sections 4.3, 4.4).
#pragma once

#include <Eigen/Dense>

namespace vision_bot_tracking
{

// Unit ray through pixel (u, v) in the camera's optical frame (z forward,
// x right, y down), from the intrinsic matrix K (camera_info.k).
Eigen::Vector3d pixel_to_ray(double u, double v, const Eigen::Matrix3d & K);

// One-sigma angular noise of a bearing: the pixel noise as an angle,
// combined with the angle the robot's own position error subtends at the
// drone's typical range. pos_var_m2 is the larger of AMCL's x and y variances.
double bearing_sigma(
  double pixel_sigma_px, double fx, double pos_var_m2, double typical_range_m);

// Midpoint of the closest points between two lines, each a point and a
// direction. Callers check that the lines are not (nearly) parallel.
Eigen::Vector3d closest_point(
  const Eigen::Vector3d & o1, const Eigen::Vector3d & d1,
  const Eigen::Vector3d & o2, const Eigen::Vector3d & d2);

}  // namespace vision_bot_tracking

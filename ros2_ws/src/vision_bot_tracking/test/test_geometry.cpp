// Camera geometry: pixel to ray, and the bearing's angular noise.
#include <gtest/gtest.h>

#include <cmath>

#include <Eigen/Dense>

#include "vision_bot_tracking/geometry.hpp"

using vision_bot_tracking::bearing_sigma;
using vision_bot_tracking::pixel_to_ray;

namespace
{
// The sky camera: 320x240, 2.0 rad horizontal field of view.
Eigen::Matrix3d sky_K()
{
  const double fx = 160.0 / std::tan(1.0);
  Eigen::Matrix3d K;
  K << fx, 0, 160.0, 0, fx, 120.0, 0, 0, 1;
  return K;
}
}  // namespace

TEST(PixelToRay, CenterPixelIsOpticalAxis)
{
  const Eigen::Vector3d r = pixel_to_ray(160.0, 120.0, sky_K());
  EXPECT_NEAR(r.x(), 0.0, 1e-12);
  EXPECT_NEAR(r.y(), 0.0, 1e-12);
  EXPECT_NEAR(r.z(), 1.0, 1e-12);
}

TEST(PixelToRay, EdgePixelIsAtHalfFov)
{
  const Eigen::Vector3d r = pixel_to_ray(0.0, 120.0, sky_K());
  EXPECT_NEAR(r.norm(), 1.0, 1e-12);
  EXPECT_NEAR(std::acos(r.z()), 1.0, 1e-9);
  EXPECT_LT(r.x(), 0.0);  // left of centre is -x in the optical frame
}

TEST(BearingSigma, CombinesPixelAndPoseTerms)
{
  // pixel term 1.5 / 100 rad, pose term sqrt(0.04) / 4 rad
  EXPECT_NEAR(bearing_sigma(1.5, 100.0, 0.04, 4.0), std::sqrt(0.015 * 0.015 + 0.0025), 1e-12);
  EXPECT_NEAR(bearing_sigma(1.5, 100.0, 0.0, 4.0), 0.015, 1e-12);
}

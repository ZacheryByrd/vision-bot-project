// Finding the drone in a sky-camera frame (spec section 4.3). No ROS here.
#pragma once

#include <optional>

#include <opencv2/core.hpp>

namespace vision_bot_tracking
{

struct DroneDetectParams
{
  double darkness = 40.0;      // grey levels darker than the sky (its median)
  double min_area_px = 6.0;    // smaller blobs are noise
  double max_area_px = 4000.0; // larger blobs are not a distant drone
};

struct PixelDetection
{
  double u;        // centroid, pixels
  double v;
  double area_px;  // blob area
};

// The drone's centroid in the frame, or nothing. The sky level is the
// frame's median grey; pixels darker than it by more than `darkness` form
// the mask, which is opened with a 3x3 kernel to drop single-pixel noise.
// The largest contour whose area is within [min_area_px, max_area_px] is the
// drone; its centroid comes from the contour's moments.
std::optional<PixelDetection> detect_drone(const cv::Mat & bgr, const DroneDetectParams & p);

}  // namespace vision_bot_tracking

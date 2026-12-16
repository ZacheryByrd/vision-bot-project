// detect_drone on synthetic skies and on real frames from the simulation
// (test/fixtures: rendered.json holds each frame's expected drone pixel,
// projected from ground truth through TF and camera_info).
#include <gtest/gtest.h>

#include <fstream>
#include <string>

#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "vision_bot_tracking/detect.hpp"

using vision_bot_tracking::DroneDetectParams;
using vision_bot_tracking::detect_drone;

namespace
{
cv::Mat sky()
{
  return cv::Mat(240, 320, CV_8UC3, cv::Scalar(200, 170, 140));
}
}  // namespace

TEST(DetectDrone, FindsDarkBlobOnSky)
{
  cv::Mat frame = sky();
  cv::circle(frame, cv::Point(100, 60), 4, cv::Scalar(30, 30, 30), cv::FILLED);
  const auto d = detect_drone(frame, DroneDetectParams{});
  ASSERT_TRUE(d.has_value());
  EXPECT_NEAR(d->u, 100.0, 1.0);
  EXPECT_NEAR(d->v, 60.0, 1.0);
  EXPECT_GT(d->area_px, 20.0);
}

TEST(DetectDrone, EmptySkyGivesNothing)
{
  EXPECT_FALSE(detect_drone(sky(), DroneDetectParams{}).has_value());
}

TEST(DetectDrone, IgnoresBlobsOutsideAreaRange)
{
  cv::Mat big = sky();
  cv::rectangle(big, cv::Rect(50, 50, 100, 100), cv::Scalar(30, 30, 30), cv::FILLED);  // 10000 px
  EXPECT_FALSE(detect_drone(big, DroneDetectParams{}).has_value());
  cv::Mat speck = sky();
  cv::rectangle(speck, cv::Rect(50, 50, 2, 2), cv::Scalar(30, 30, 30), cv::FILLED);  // 4 px
  EXPECT_FALSE(detect_drone(speck, DroneDetectParams{}).has_value());
}

TEST(DetectDrone, IgnoresFaintBlobs)
{
  cv::Mat frame = sky();  // grey level about 170; a blob only 20 darker is not the drone
  cv::circle(frame, cv::Point(100, 60), 6, cv::Scalar(180, 150, 120), cv::FILLED);
  EXPECT_FALSE(detect_drone(frame, DroneDetectParams{}).has_value());
}

TEST(DetectDrone, FindsDroneInRenderedFrames)
{
  std::ifstream in(std::string(FIXTURE_DIR) + "/rendered.json");
  const auto cases = nlohmann::json::parse(in);
  ASSERT_GE(cases.size(), 6u);
  for (const auto & c : cases) {
    const std::string name = c["image"];
    const cv::Mat frame = cv::imread(std::string(FIXTURE_DIR) + "/" + name, cv::IMREAD_COLOR);
    ASSERT_FALSE(frame.empty()) << name;
    const auto d = detect_drone(frame, DroneDetectParams{});
    ASSERT_TRUE(d.has_value()) << name;
    // 3.5 px, not 2: the expected pixel was projected from the latest ground
    // truth when the frame arrived, not from the truth at its render stamp.
    // At up to 2 m/s and ~0.1 s camera latency the drone moves up to ~0.2 m,
    // about 3 px at 6 m (the offsets are all along the direction of flight).
    // The synthetic test above holds the detector itself to 1 px.
    EXPECT_NEAR(d->u, c["u"].get<double>(), 3.5) << name;
    EXPECT_NEAR(d->v, c["v"].get<double>(), 3.5) << name;
  }
}

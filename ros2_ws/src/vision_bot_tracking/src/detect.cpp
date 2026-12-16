#include "vision_bot_tracking/detect.hpp"

#include <vector>

#include <opencv2/imgproc.hpp>

namespace vision_bot_tracking
{

namespace
{
// Median grey level of an 8-bit single-channel image, from its histogram.
int median_grey(const cv::Mat & grey)
{
  int hist[256] = {0};
  for (int r = 0; r < grey.rows; ++r) {
    const uchar * row = grey.ptr<uchar>(r);
    for (int c = 0; c < grey.cols; ++c) {
      ++hist[row[c]];
    }
  }
  const long half = static_cast<long>(grey.total()) / 2;
  long seen = 0;
  for (int level = 0; level < 256; ++level) {
    seen += hist[level];
    if (seen > half) {
      return level;
    }
  }
  return 255;
}
}  // namespace

std::optional<PixelDetection> detect_drone(const cv::Mat & bgr, const DroneDetectParams & p)
{
  cv::Mat grey;
  cv::cvtColor(bgr, grey, cv::COLOR_BGR2GRAY);
  const double sky = median_grey(grey);

  // Pixels darker than the sky by more than `darkness`.
  cv::Mat mask;
  cv::threshold(grey, mask, sky - p.darkness, 255, cv::THRESH_BINARY_INV);
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN,
    cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)));

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

  std::optional<PixelDetection> best;
  for (const auto & contour : contours) {
    const cv::Moments m = cv::moments(contour);
    const double area = m.m00;
    if (area < p.min_area_px || area > p.max_area_px) {
      continue;
    }
    if (!best || area > best->area_px) {
      best = PixelDetection{m.m10 / m.m00, m.m01 / m.m00, area};
    }
  }
  return best;
}

}  // namespace vision_bot_tracking

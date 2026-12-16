// drone_detector: one per robot. Finds the drone in the robot's sky-camera
// frames and publishes each sighting as a bearing in the map frame
// (spec section 4.3).
//
// Subscribes  sky_camera/image_raw, sky_camera/camera_info, amcl_pose
//             (relative: run it in the robot's namespace)
// Publishes   /drone/bearings  vision_bot_interfaces/BearingMeasurement
// Parameters  robot (required), pixel_sigma_px 1.5, typical_range_m 4.0,
//             darkness 40, min_area_px 6, max_area_px 4000
//
// A frame without a detection, or without a map pose for the camera at the
// image stamp (TF not ready, AMCL not localized), publishes nothing.

#include <algorithm>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/exceptions.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <vision_bot_interfaces/msg/bearing_measurement.hpp>

#include "vision_bot_tracking/detect.hpp"
#include "vision_bot_tracking/geometry.hpp"
#include "vision_bot_tracking/nodes.hpp"

namespace vision_bot_tracking
{

class DroneDetector : public rclcpp::Node
{
public:
  explicit DroneDetector(const rclcpp::NodeOptions & options)
  : Node("drone_detector", options),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    robot_ = declare_parameter<std::string>("robot", "");
    if (robot_.empty()) {
      throw std::invalid_argument("parameter 'robot' is required (e.g. robot1)");
    }
    pixel_sigma_px_ = declare_parameter<double>("pixel_sigma_px", 1.5);
    typical_range_m_ = declare_parameter<double>("typical_range_m", 4.0);
    params_.darkness = declare_parameter<double>("darkness", params_.darkness);
    params_.min_area_px = declare_parameter<double>("min_area_px", params_.min_area_px);
    params_.max_area_px = declare_parameter<double>("max_area_px", params_.max_area_px);

    bearing_pub_ = create_publisher<vision_bot_interfaces::msg::BearingMeasurement>(
      "/drone/bearings", 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "sky_camera/camera_info", 10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        K_ = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(msg->k.data());
      });
    amcl_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "amcl_pose", 10,
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
        pos_var_m2_ = std::max(msg->pose.covariance[0], msg->pose.covariance[7]);
      });
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "sky_camera/image_raw", 10,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_image(msg);});

    RCLCPP_INFO(get_logger(), "drone_detector up for %s", robot_.c_str());
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    if (!K_) {
      return;  // waiting for camera_info
    }
    const cv_bridge::CvImageConstPtr frame = cv_bridge::toCvShare(msg, "bgr8");
    const auto detection = detect_drone(frame->image, params_);
    if (!detection) {
      return;
    }

    Eigen::Isometry3d map_from_camera;
    try {
      map_from_camera = tf2::transformToEigen(tf_buffer_.lookupTransform(
          "map", msg->header.frame_id, msg->header.stamp, rclcpp::Duration::from_seconds(0.05)));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "no map pose for %s at the image stamp, skipping: %s",
        msg->header.frame_id.c_str(), e.what());
      return;
    }

    const Eigen::Vector3d ray = pixel_to_ray(detection->u, detection->v, *K_);
    const Eigen::Vector3d origin = map_from_camera.translation();
    const Eigen::Vector3d direction = (map_from_camera.linear() * ray).normalized();

    vision_bot_interfaces::msg::BearingMeasurement out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = "map";
    out.robot = robot_;
    out.origin.x = origin.x();
    out.origin.y = origin.y();
    out.origin.z = origin.z();
    out.direction.x = direction.x();
    out.direction.y = direction.y();
    out.direction.z = direction.z();
    out.sigma_rad = bearing_sigma(pixel_sigma_px_, (*K_)(0, 0), pos_var_m2_, typical_range_m_);
    out.blob_area_px = detection->area_px;
    bearing_pub_->publish(out);
  }

  std::string robot_;
  double pixel_sigma_px_;
  double typical_range_m_;
  double pos_var_m2_ = 0.0;  // larger of AMCL's x and y variances; 0 until AMCL reports
  DroneDetectParams params_;
  std::optional<Eigen::Matrix3d> K_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<vision_bot_interfaces::msg::BearingMeasurement>::SharedPtr bearing_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
};

rclcpp::Node::SharedPtr make_drone_detector(const rclcpp::NodeOptions & options)
{
  return std::make_shared<DroneDetector>(options);
}

}  // namespace vision_bot_tracking

RCLCPP_COMPONENTS_REGISTER_NODE(vision_bot_tracking::DroneDetector)

// drone_tracker: one for the whole fleet. Fuses every robot's bearings into
// one drone track with DroneFilter and publishes it (spec section 4.4).
//
// Subscribes  /drone/bearings  vision_bot_interfaces/BearingMeasurement
// Publishes   /drone/track     vision_bot_interfaces/DroneTrack, 10 Hz while a
//             track exists; LOST is published once, then the track is cleared.
// Parameters  the FilterParams fields (accel_sigma 1.0, max_lag_s 0.2,
//             init_window_s 0.5, min_init_angle_deg 10, max_init_range_m 20,
//             gate 9.21, coast_after_s 0.5, lost_after_s 3.0, confirm_updates 5)
//
// Times are the node clock's: run with use_sim_time in simulation, so bearing
// stamps and the publish timer share one clock.

#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <vision_bot_interfaces/msg/bearing_measurement.hpp>
#include <vision_bot_interfaces/msg/drone_track.hpp>

#include "vision_bot_tracking/drone_filter.hpp"
#include "vision_bot_tracking/nodes.hpp"

namespace vision_bot_tracking
{

using vision_bot_interfaces::msg::BearingMeasurement;
using vision_bot_interfaces::msg::DroneTrack;

namespace
{
FilterParams declare_filter_params(rclcpp::Node & node)
{
  FilterParams p;
  p.accel_sigma = node.declare_parameter<double>("accel_sigma", p.accel_sigma);
  p.max_lag_s = node.declare_parameter<double>("max_lag_s", p.max_lag_s);
  p.init_window_s = node.declare_parameter<double>("init_window_s", p.init_window_s);
  p.min_init_angle_deg = node.declare_parameter<double>("min_init_angle_deg",
      p.min_init_angle_deg);
  p.max_init_range_m = node.declare_parameter<double>("max_init_range_m", p.max_init_range_m);
  p.gate = node.declare_parameter<double>("gate", p.gate);
  p.coast_after_s = node.declare_parameter<double>("coast_after_s", p.coast_after_s);
  p.lost_after_s = node.declare_parameter<double>("lost_after_s", p.lost_after_s);
  p.confirm_updates = static_cast<int>(
    node.declare_parameter<int>("confirm_updates", p.confirm_updates));
  return p;
}

uint8_t to_msg_status(Status s)
{
  switch (s) {
    case Status::Tentative: return DroneTrack::TENTATIVE;
    case Status::Confirmed: return DroneTrack::CONFIRMED;
    case Status::Coasting: return DroneTrack::COASTING;
    default: return DroneTrack::LOST;
  }
}
}  // namespace

class DroneTracker : public rclcpp::Node
{
public:
  explicit DroneTracker(const rclcpp::NodeOptions & options)
  : Node("drone_tracker", options),
    filter_(declare_filter_params(*this))  // throws std::invalid_argument on bad values
  {
    track_pub_ = create_publisher<DroneTrack>("/drone/track", 10);
    bearing_sub_ = create_subscription<BearingMeasurement>(
      "/drone/bearings", 50,
      [this](BearingMeasurement::ConstSharedPtr msg) {on_bearing(*msg);});
    // On the node clock, so it follows /clock under use_sim_time.
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::milliseconds(100),
        [this]() {publish_track();});
    RCLCPP_INFO(get_logger(), "drone_tracker up, fusing /drone/bearings");
  }

private:
  void on_bearing(const BearingMeasurement & m)
  {
    Bearing b;
    b.t = rclcpp::Time(m.header.stamp).seconds();
    b.robot = m.robot;
    b.origin = Eigen::Vector3d(m.origin.x, m.origin.y, m.origin.z);
    b.direction = Eigen::Vector3d(m.direction.x, m.direction.y, m.direction.z).normalized();
    b.sigma = m.sigma_rad;
    if (filter_.add(b) == DroneFilter::Result::Initialized) {
      RCLCPP_INFO(get_logger(), "track started");
    }
  }

  void publish_track()
  {
    const rclcpp::Time now = get_clock()->now();
    const double t = now.seconds();
    const Status status = filter_.status(t);
    if (status == Status::None) {
      return;
    }
    const auto x = filter_.state_at(t);
    const auto P = filter_.covariance_at(t);

    DroneTrack msg;
    msg.header.stamp = now;
    msg.header.frame_id = "map";
    msg.status = to_msg_status(status);
    msg.position.x = x(0);
    msg.position.y = x(1);
    msg.position.z = x(2);
    msg.velocity.x = x(3);
    msg.velocity.y = x(4);
    msg.velocity.z = x(5);
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 6; ++c) {
        msg.covariance[r * 6 + c] = P(r, c);
      }
    }
    msg.robots = filter_.robots_since(t - 1.0);
    msg.seconds_since_update = t - filter_.last_applied();
    msg.rejected = filter_.rejected();
    track_pub_->publish(msg);

    if (status == Status::Lost) {
      RCLCPP_INFO(get_logger(), "track lost");
      filter_.reset();
    }
  }

  DroneFilter filter_;
  rclcpp::Publisher<DroneTrack>::SharedPtr track_pub_;
  rclcpp::Subscription<BearingMeasurement>::SharedPtr bearing_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

rclcpp::Node::SharedPtr make_drone_tracker(const rclcpp::NodeOptions & options)
{
  return std::make_shared<DroneTracker>(options);
}

}  // namespace vision_bot_tracking

RCLCPP_COMPONENTS_REGISTER_NODE(vision_bot_tracking::DroneTracker)

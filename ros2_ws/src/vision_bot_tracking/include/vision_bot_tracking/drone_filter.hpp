// The drone tracker's filter (spec section 4.4): an extended Kalman filter on
// the drone's map-frame position and velocity, updated by bearings from any
// robot. No ROS here.
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace vision_bot_tracking
{

// One sighting: the direction from a robot's camera toward the drone.
struct Bearing
{
  double t;                   // seconds (the image stamp)
  std::string robot;
  Eigen::Vector3d origin;     // camera position, map frame
  Eigen::Vector3d direction;  // unit vector toward the drone, map frame
  double sigma;               // one-sigma angular noise, radians
};

struct FilterParams
{
  double accel_sigma = 1.0;          // white acceleration, m/s^2 per axis
  double max_lag_s = 0.2;            // older bearings are refused
  double init_window_s = 0.5;        // two robots' bearings this close in time start a track
  double min_init_angle_deg = 10.0;  // ... if their sight lines are this far apart
  double max_init_range_m = 20.0;    // ... and they meet within this range, above the ground
  double gate = 9.21;                // chi-square 99% for 2 dof
  double coast_after_s = 0.5;
  double lost_after_s = 3.0;
  int confirm_updates = 5;           // accepted bearings after the start that confirm a track
};

enum class Status { None = 0, Tentative = 1, Confirmed = 2, Coasting = 3, Lost = 4 };

class DroneFilter
{
public:
  using State = Eigen::Matrix<double, 6, 1>;      // px, py, pz, vx, vy, vz
  using Covariance = Eigen::Matrix<double, 6, 6>;

  // Throws std::invalid_argument on a non-positive accel_sigma, gate or lost_after_s.
  explicit DroneFilter(FilterParams p);

  enum class Result { Applied, Initialized, Buffered, Rejected, Stale };

  // Bearings may arrive in any order. Without a track, they are kept until
  // two robots' sight lines start one. With a track, a bearing older than the
  // newest applied one by more than max_lag_s is Stale; one within the lag is
  // applied at its own time (the state is projected back along its velocity).
  Result add(const Bearing & b);

  // None before a track, Lost once lost_after_s has passed without an applied
  // bearing, Coasting after coast_after_s, else Tentative or Confirmed.
  Status status(double t) const;

  State state_at(double t) const;           // predicted to t
  Covariance covariance_at(double t) const;
  std::vector<std::string> robots_since(double t) const;  // robots with an update at or after t
  std::uint32_t rejected() const;
  double last_applied() const;  // time of the newest applied bearing
  void reset();  // forget the track (called after LOST is published)

private:
  void predict_to(double t);
  bool try_initialize(const Bearing & b);

  FilterParams p_;
  bool active_ = false;
  double t_ = 0.0;             // time of x_ and P_
  double last_applied_ = 0.0;  // newest applied bearing
  State x_ = State::Zero();
  Covariance P_ = Covariance::Zero();
  int updates_ = 0;            // accepted bearings since the track started
  std::uint32_t rejected_ = 0;
  std::map<std::string, double> last_update_;  // robot -> time of its last applied bearing
  std::vector<Bearing> pending_;               // bearings waiting to start a track
};

}  // namespace vision_bot_tracking

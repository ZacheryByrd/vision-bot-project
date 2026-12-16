#include "vision_bot_tracking/drone_filter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "vision_bot_tracking/geometry.hpp"

namespace vision_bot_tracking
{

namespace
{
constexpr double PI = 3.14159265358979323846;
// Above this elevation the azimuth is ill-defined (the drone is nearly
// overhead), so a bearing updates the filter with its elevation only.
constexpr double OVERHEAD_RAD = 85.0 * PI / 180.0;
constexpr double GATE_1DOF = 6.635;  // chi-square 99% for 1 dof (elevation-only update)

double wrap(double a)
{
  while (a > PI) {a -= 2.0 * PI;}
  while (a <= -PI) {a += 2.0 * PI;}
  return a;
}

// Constant velocity with white acceleration, piecewise constant over dt
// (sigma per axis): the process the tracker assumes for the drone.
void predict(DroneFilter::State & x, DroneFilter::Covariance & P, double dt, double accel_sigma)
{
  if (dt <= 0.0) {
    return;
  }
  DroneFilter::Covariance F = DroneFilter::Covariance::Identity();
  F.topRightCorner<3, 3>() = dt * Eigen::Matrix3d::Identity();
  const double q = accel_sigma * accel_sigma;
  DroneFilter::Covariance Q = DroneFilter::Covariance::Zero();
  Q.topLeftCorner<3, 3>() = q * dt * dt * dt * dt / 4.0 * Eigen::Matrix3d::Identity();
  Q.topRightCorner<3, 3>() = q * dt * dt * dt / 2.0 * Eigen::Matrix3d::Identity();
  Q.bottomLeftCorner<3, 3>() = Q.topRightCorner<3, 3>();
  Q.bottomRightCorner<3, 3>() = q * dt * dt * Eigen::Matrix3d::Identity();
  x = F * x;
  P = F * P * F.transpose() + Q;
}
}  // namespace

DroneFilter::DroneFilter(FilterParams p)
: p_(p)
{
  if (!(p_.accel_sigma > 0.0) || !(p_.gate > 0.0) || !(p_.lost_after_s > 0.0)) {
    throw std::invalid_argument("accel_sigma, gate and lost_after_s must be positive");
  }
}

void DroneFilter::predict_to(double t)
{
  predict(x_, P_, t - t_, p_.accel_sigma);
  t_ = std::max(t_, t);
}

bool DroneFilter::try_initialize(const Bearing & b)
{
  // Keep only bearings that could still pair with a newer one.
  pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
    [&](const Bearing & old) {return old.t < b.t - p_.init_window_s;}), pending_.end());

  const double min_angle = p_.min_init_angle_deg * PI / 180.0;
  for (const Bearing & other : pending_) {
    if (other.robot == b.robot || std::abs(other.t - b.t) > p_.init_window_s) {
      continue;
    }
    const double angle = std::acos(std::clamp(other.direction.dot(b.direction), -1.0, 1.0));
    if (angle < min_angle) {
      continue;  // nearly parallel sight lines: the crossing point is unreliable
    }
    const Eigen::Vector3d c = closest_point(other.origin, other.direction, b.origin, b.direction);
    if (c.z() <= 0.0 || (c - other.origin).norm() > p_.max_init_range_m ||
      (c - b.origin).norm() > p_.max_init_range_m)
    {
      continue;
    }
    x_.setZero();
    x_.head<3>() = c;
    P_ = 4.0 * Covariance::Identity();  // 4 m^2 on position, 4 (m/s)^2 on velocity
    t_ = std::max(other.t, b.t);
    last_applied_ = t_;
    last_update_.clear();
    last_update_[other.robot] = other.t;
    last_update_[b.robot] = b.t;
    updates_ = 0;
    active_ = true;
    pending_.clear();
    return true;
  }
  pending_.push_back(b);
  return false;
}

DroneFilter::Result DroneFilter::add(const Bearing & b)
{
  if (!active_) {
    return try_initialize(b) ? Result::Initialized : Result::Buffered;
  }
  if (b.t < last_applied_ - p_.max_lag_s) {
    return Result::Stale;
  }
  // A newer bearing moves the filter forward; an older one (within the lag)
  // is compared with the position projected back along the velocity.
  if (b.t > t_) {
    predict_to(b.t);
  }
  const double tau = b.t - t_;  // <= 0

  const Eigen::Vector3d pos = x_.head<3>() + tau * x_.tail<3>();
  const Eigen::Vector3d d = pos - b.origin;
  const double rho2 = d.x() * d.x() + d.y() * d.y();
  const double rho = std::sqrt(rho2);
  const double r2 = d.squaredNorm();
  if (r2 < 1e-6) {
    return Result::Rejected;  // the estimate sits on the camera: no usable geometry
  }

  const double el_meas = std::atan2(b.direction.z(),
      std::hypot(b.direction.x(), b.direction.y()));
  const double el_pred = std::atan2(d.z(), rho);
  const bool overhead = el_meas > OVERHEAD_RAD || el_pred > OVERHEAD_RAD || rho < 1e-6;

  // Jacobian of (azimuth, elevation) with respect to the position at b.t;
  // the velocity enters through the projection back by tau.
  Eigen::RowVector3d d_el = Eigen::RowVector3d::Zero();
  if (rho >= 1e-6) {
    d_el << -d.z() * d.x() / (r2 * rho), -d.z() * d.y() / (r2 * rho), rho / r2;
  }
  const int m = overhead ? 1 : 2;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, 6);
  Eigen::VectorXd y(m);
  if (overhead) {
    H.block<1, 3>(0, 0) = d_el;
    y(0) = el_meas - el_pred;
  } else {
    Eigen::RowVector3d d_az;
    d_az << -d.y() / rho2, d.x() / rho2, 0.0;
    H.block<1, 3>(0, 0) = d_az;
    H.block<1, 3>(1, 0) = d_el;
    const double az_meas = std::atan2(b.direction.y(), b.direction.x());
    y(0) = wrap(az_meas - std::atan2(d.y(), d.x()));
    y(1) = el_meas - el_pred;
  }
  H.rightCols<3>() = tau * H.leftCols<3>();

  const Eigen::MatrixXd R = b.sigma * b.sigma * Eigen::MatrixXd::Identity(m, m);
  const Eigen::MatrixXd S = H * P_ * H.transpose() + R;
  const double nis = y.dot(S.ldlt().solve(y));
  if (nis > (overhead ? GATE_1DOF : p_.gate)) {
    ++rejected_;
    return Result::Rejected;
  }

  const Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();
  x_ += K * y;
  const Covariance I_KH = Covariance::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();  // Joseph form
  P_ = 0.5 * (P_ + P_.transpose());

  ++updates_;
  last_applied_ = std::max(last_applied_, b.t);
  last_update_[b.robot] = std::max(last_update_[b.robot], b.t);
  return Result::Applied;
}

Status DroneFilter::status(double t) const
{
  if (!active_) {
    return Status::None;
  }
  const double since = t - last_applied_;
  if (since > p_.lost_after_s) {
    return Status::Lost;
  }
  if (since > p_.coast_after_s) {
    return Status::Coasting;
  }
  return updates_ >= p_.confirm_updates ? Status::Confirmed : Status::Tentative;
}

DroneFilter::State DroneFilter::state_at(double t) const
{
  State x = x_;
  Covariance P = P_;
  predict(x, P, t - t_, p_.accel_sigma);
  return x;
}

DroneFilter::Covariance DroneFilter::covariance_at(double t) const
{
  State x = x_;
  Covariance P = P_;
  predict(x, P, t - t_, p_.accel_sigma);
  return P;
}

std::vector<std::string> DroneFilter::robots_since(double t) const
{
  std::vector<std::string> robots;
  for (const auto & [robot, last] : last_update_) {
    if (last >= t) {
      robots.push_back(robot);
    }
  }
  return robots;
}

std::uint32_t DroneFilter::rejected() const
{
  return rejected_;
}

double DroneFilter::last_applied() const
{
  return last_applied_;
}

void DroneFilter::reset()
{
  active_ = false;
  t_ = 0.0;
  last_applied_ = 0.0;
  x_.setZero();
  P_.setZero();
  updates_ = 0;
  rejected_ = 0;
  last_update_.clear();
  pending_.clear();
}

}  // namespace vision_bot_tracking

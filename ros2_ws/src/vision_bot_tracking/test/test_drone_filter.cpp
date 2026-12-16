// DroneFilter on synthetic bearings (spec section 4.4, plan Task 4).
//
// simulate() flies a drone whose motion follows the filter's own model
// (constant velocity plus white acceleration, sigma accel_sigma per step), so
// the consistency test checks the filter against the process it assumes.
#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "vision_bot_tracking/drone_filter.hpp"
#include "vision_bot_tracking/geometry.hpp"

using vision_bot_tracking::Bearing;
using vision_bot_tracking::DroneFilter;
using vision_bot_tracking::FilterParams;
using vision_bot_tracking::Status;
using vision_bot_tracking::closest_point;
using Result = DroneFilter::Result;

namespace
{
const Eigen::Vector3d R1(0.0, 0.0, 0.2);   // robot1's camera
const Eigen::Vector3d R2(-2.5, 0.0, 0.2);  // robot2's camera
constexpr double PI = 3.14159265358979323846;

// A bearing from `origin` toward `target`, with azimuth and elevation noise.
Bearing bearing(double t, const std::string & robot, const Eigen::Vector3d & origin,
  const Eigen::Vector3d & target, double sigma, std::mt19937 * rng = nullptr)
{
  const Eigen::Vector3d d = target - origin;
  double az = std::atan2(d.y(), d.x());
  double el = std::atan2(d.z(), std::hypot(d.x(), d.y()));
  if (rng) {
    std::normal_distribution<double> n(0.0, sigma);
    az += n(*rng);
    el += n(*rng);
  }
  const Eigen::Vector3d dir(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
  return Bearing{t, robot, origin, dir, sigma};
}

struct Truth
{
  double t;
  Eigen::Matrix<double, 6, 1> x;
};

// The drone flown with the filter's model: x += v dt + a dt^2/2, v += a dt,
// a ~ N(0, accel_sigma^2) per axis per step. Bearings alternate robot1 and
// robot2 at 30 Hz combined (15 Hz each), one per step.
struct Flight
{
  std::vector<Truth> truth;
  std::vector<Bearing> bearings;
};

Flight simulate(unsigned seed, int steps, double noise_rad, double accel_sigma,
  Eigen::Vector3d p0 = Eigen::Vector3d(1.0, 4.0, 4.0),
  Eigen::Vector3d v0 = Eigen::Vector3d(0.5, -0.3, 0.0))
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> accel(0.0, accel_sigma);
  const double dt = 1.0 / 30.0;
  Eigen::Vector3d p = p0, v = v0;
  Flight run;
  for (int k = 0; k < steps; ++k) {
    const double t = k * dt;
    Eigen::Matrix<double, 6, 1> x;
    x << p, v;
    run.truth.push_back({t, x});
    const bool first = (k % 2 == 0);
    run.bearings.push_back(bearing(t, first ? "robot1" : "robot2", first ? R1 : R2, p,
      noise_rad, &rng));
    const Eigen::Vector3d a(accel(rng), accel(rng), accel(rng));
    p += v * dt + 0.5 * a * dt * dt;
    v += a * dt;
  }
  return run;
}
}  // namespace

TEST(DroneFilter, ClosestPointOfCrossingLines)
{
  const Eigen::Vector3d c = closest_point(
    Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(1, 0, 0),
    Eigen::Vector3d(0, 1, 1), Eigen::Vector3d(0, -1, 0));
  EXPECT_NEAR((c - Eigen::Vector3d(0, 0, 0.5)).norm(), 0.0, 1e-12);
}

TEST(DroneFilter, ParallelLinesDoNotInitialize)
{
  DroneFilter f(FilterParams{});
  // Two robots, but sight lines only about 5 degrees apart: a target 30 m away.
  const Eigen::Vector3d far(-1.25, 30.0, 4.0);
  EXPECT_EQ(f.add(bearing(0.0, "robot1", R1, far, 0.0)), Result::Buffered);
  EXPECT_EQ(f.add(bearing(0.05, "robot2", R2, far, 0.0)), Result::Buffered);
  EXPECT_EQ(f.status(0.05), Status::None);
}

TEST(DroneFilter, InitializesFromTwoRobots)
{
  DroneFilter f(FilterParams{});
  const Eigen::Vector3d target(1.0, 4.0, 4.0);
  EXPECT_EQ(f.add(bearing(0.0, "robot1", R1, target, 0.0)), Result::Buffered);
  EXPECT_EQ(f.add(bearing(0.0, "robot2", R2, target, 0.0)), Result::Initialized);
  EXPECT_EQ(f.status(0.0), Status::Tentative);
  EXPECT_NEAR((f.state_at(0.0).head<3>() - target).norm(), 0.0, 1e-9);
}

TEST(DroneFilter, SingleRobotNeverInitializes)
{
  DroneFilter f(FilterParams{});
  const Eigen::Vector3d target(1.0, 4.0, 4.0);
  for (int k = 0; k < 150; ++k) {
    EXPECT_NE(f.add(bearing(k / 15.0, "robot1", R1, target, 0.0)), Result::Initialized);
  }
  EXPECT_EQ(f.status(10.0), Status::None);
}

TEST(DroneFilter, ConvergesOnStraightPath)
{
  const Flight run = simulate(1, 200, 0.01, 0.0);  // no acceleration: a straight line
  DroneFilter f(FilterParams{});
  int applied = 0;
  size_t k = 0;
  for (; k < run.bearings.size() && applied < 20; ++k) {
    applied += (f.add(run.bearings[k]) == Result::Applied);
  }
  ASSERT_EQ(applied, 20);
  const Truth & truth = run.truth[k - 1];  // the step of the 20th update
  const auto x = f.state_at(truth.t);
  const auto P = f.covariance_at(truth.t);
  for (int i = 0; i < 3; ++i) {
    EXPECT_LT(std::abs(x(i) - truth.x(i)), 3.0 * std::sqrt(P(i, i))) << "axis " << i;
  }
  EXPECT_LT((x.head<3>() - truth.x.head<3>()).norm(), 0.3);
}

TEST(DroneFilter, ConsistentOverSeededRuns)
{
  // Average normalized estimation error squared (6 states) over 50 seeded
  // runs. 50 x NEES ~ chi-square(300) when the filter is consistent; its 95%
  // band is [252.9, 350.7], i.e. [5.06, 7.01] for the 50-run average. The
  // average over steps 60-199 (after the starting transient) must be in it.
  const int runs = 50, steps = 200, skip = 60;
  FilterParams params;
  std::vector<double> nees_sum(steps, 0.0);
  std::vector<int> nees_count(steps, 0);
  for (int s = 0; s < runs; ++s) {
    const Flight run = simulate(100 + s, steps, 0.01, params.accel_sigma);
    DroneFilter f(params);
    for (int k = 0; k < steps; ++k) {
      f.add(run.bearings[k]);
      if (f.status(run.truth[k].t) == Status::None) {
        continue;
      }
      // A concrete type, not auto: an Eigen expression would keep a reference
      // to state_at()'s temporary, which is gone by the next line.
      const DroneFilter::State e = f.state_at(run.truth[k].t) - run.truth[k].x;
      const auto P = f.covariance_at(run.truth[k].t);
      nees_sum[k] += e.dot(P.ldlt().solve(e));
      ++nees_count[k];
    }
  }
  double total = 0.0;
  int n = 0;
  for (int k = skip; k < steps; ++k) {
    ASSERT_EQ(nees_count[k], runs) << "step " << k;
    total += nees_sum[k] / runs;
    ++n;
  }
  const double anees = total / n;
  EXPECT_GT(anees, 5.06);
  EXPECT_LT(anees, 7.01);
}

TEST(DroneFilter, ConfirmsAfterFiveUpdates)
{
  const Flight run = simulate(2, 40, 0.01, 0.0);
  DroneFilter f(FilterParams{});
  int after_init = -1;
  for (const auto & b : run.bearings) {
    const Result r = f.add(b);
    if (r == Result::Initialized) {
      after_init = 0;
      continue;
    }
    if (after_init >= 0 && r == Result::Applied) {
      ++after_init;
      EXPECT_EQ(f.status(b.t), after_init >= 5 ? Status::Confirmed : Status::Tentative)
        << "after " << after_init << " updates";
      if (after_init == 6) {
        break;
      }
    }
  }
  EXPECT_EQ(after_init, 6);
}

TEST(DroneFilter, CoastsThenLost)
{
  const Flight run = simulate(3, 60, 0.01, 0.0);
  DroneFilter f(FilterParams{});
  for (const auto & b : run.bearings) {
    f.add(b);
  }
  const double last = run.bearings.back().t;
  EXPECT_EQ(f.status(last + 0.4), Status::Confirmed);
  EXPECT_EQ(f.status(last + 0.6), Status::Coasting);
  EXPECT_EQ(f.status(last + 2.9), Status::Coasting);
  EXPECT_EQ(f.status(last + 3.1), Status::Lost);
}

TEST(DroneFilter, RejectsOutlier)
{
  const Flight run = simulate(4, 90, 0.01, 0.0);
  DroneFilter f(FilterParams{});
  for (const auto & b : run.bearings) {
    f.add(b);
  }
  // The 99% gate rejects about 1% of good bearings, so count from here.
  const auto before = f.rejected();
  const Truth & last = run.truth.back();
  Bearing bad = bearing(last.t + 1.0 / 30.0, "robot1", R1, last.x.head<3>(), 0.01);
  const double az = std::atan2(bad.direction.y(), bad.direction.x()) + 20.0 * PI / 180.0;
  const double el = std::asin(bad.direction.z());
  bad.direction = Eigen::Vector3d(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az),
      std::sin(el));
  EXPECT_EQ(f.add(bad), Result::Rejected);
  EXPECT_EQ(f.rejected(), before + 1);
}

TEST(DroneFilter, StaleBearingRefused)
{
  const Flight run = simulate(5, 60, 0.01, 0.0);
  DroneFilter f(FilterParams{});
  for (const auto & b : run.bearings) {
    f.add(b);
  }
  const Truth & old = run.truth[run.truth.size() - 10];  // 0.3 s before the last bearing
  EXPECT_EQ(f.add(bearing(old.t, "robot1", R1, old.x.head<3>(), 0.01)), Result::Stale);
}

TEST(DroneFilter, OutOfOrderWithinLagApplied)
{
  const Flight run = simulate(6, 60, 0.01, 0.0);
  DroneFilter f(FilterParams{});
  for (const auto & b : run.bearings) {
    f.add(b);
  }
  const Truth & recent = run.truth[run.truth.size() - 3];  // 0.067 s before the last
  EXPECT_EQ(f.add(bearing(recent.t, "robot1", R1, recent.x.head<3>(), 0.01)), Result::Applied);
}

TEST(DroneFilter, AzimuthResidualWrapsAcrossPi)
{
  // West of robot1, moving north across y = 0: robot1's azimuth jumps from
  // -pi to +pi as the drone crosses.
  const Flight run = simulate(7, 150, 0.01, 0.0, Eigen::Vector3d(-4.0, -1.0, 3.0),
      Eigen::Vector3d(0.0, 0.5, 0.0));
  DroneFilter f(FilterParams{});
  for (const auto & b : run.bearings) {
    f.add(b);
  }
  // A wrap bug would reject every robot1 bearing after the crossing (about
  // 40); the 99% gate alone rejects about 1% of 150.
  EXPECT_LE(f.rejected(), 5u);
  const Truth & last = run.truth.back();
  EXPECT_LT((f.state_at(last.t).head<3>() - last.x.head<3>()).norm(), 0.3);
}

TEST(DroneFilter, OverheadBearingStaysFinite)
{
  // Straight above robot1: its bearings point (nearly) straight up, where
  // azimuth is undefined.
  const Flight run = simulate(8, 90, 0.01, 0.0, Eigen::Vector3d(0.0, 0.0, 4.0),
      Eigen::Vector3d(0.0, 0.0, 0.0));
  DroneFilter f(FilterParams{});
  for (const auto & b : run.bearings) {
    f.add(b);
  }
  const auto x = f.state_at(run.truth.back().t);
  const auto P = f.covariance_at(run.truth.back().t);
  EXPECT_TRUE(x.allFinite());
  EXPECT_TRUE(P.allFinite());
  EXPECT_LT((x.head<3>() - Eigen::Vector3d(0.0, 0.0, 4.0)).norm(), 0.3);
}

TEST(DroneFilter, OneRobotGrowsUncertaintyAlongLineOfSight)
{
  const Flight run = simulate(9, 300, 0.01, 0.0, Eigen::Vector3d(1.0, 4.0, 4.0),
      Eigen::Vector3d(0.0, 0.0, 0.0));
  DroneFilter f(FilterParams{});
  for (size_t k = 0; k < run.bearings.size(); ++k) {
    // Both robots for the first 90 steps (3 s), then robot1 only.
    if (k < 90 || run.bearings[k].robot == "robot1") {
      f.add(run.bearings[k]);
    }
  }
  const double t = run.truth.back().t;
  const Eigen::Matrix3d Ppos = f.covariance_at(t).topLeftCorner<3, 3>();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(Ppos);
  const Eigen::Vector3d major = eig.eigenvectors().col(2);  // largest eigenvalue
  const Eigen::Vector3d sight = (Eigen::Vector3d(1.0, 4.0, 4.0) - R1).normalized();
  const double angle = std::acos(std::min(1.0, std::abs(major.dot(sight))));
  EXPECT_LT(angle, 15.0 * PI / 180.0);
}

TEST(DroneFilter, InvalidParamsThrow)
{
  FilterParams p;
  p.accel_sigma = -1.0;
  EXPECT_THROW(DroneFilter{p}, std::invalid_argument);
  p = FilterParams{};
  p.gate = 0.0;
  EXPECT_THROW(DroneFilter{p}, std::invalid_argument);
  p = FilterParams{};
  p.lost_after_s = 0.0;
  EXPECT_THROW(DroneFilter{p}, std::invalid_argument);
}

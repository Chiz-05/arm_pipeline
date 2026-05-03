#include "time_param_set/toppra_time_parameterizer.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <sstream>
#include <stdexcept>

#include <Eigen/Core>

#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path/piecewise_poly_path.hpp>
#include <toppra/parametrizer.hpp>
#include <toppra/parametrizer/const_accel.hpp>
#include <toppra/parametrizer/spline.hpp>

namespace time_param_set {
namespace {

constexpr double kMinSegmentLength = 1e-6;

toppra::Vector to_eigen_vector(const std::vector<double> &values) {
  toppra::Vector result(static_cast<Eigen::Index>(values.size()));
  for (Eigen::Index index = 0; index < result.size(); ++index) {
    result[index] = values[static_cast<std::size_t>(index)];
  }
  return result;
}

std::vector<double> to_std_vector(const toppra::Vector &values) {
  std::vector<double> result(static_cast<std::size_t>(values.size()), 0.0);
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    result[static_cast<std::size_t>(index)] = values[index];
  }
  return result;
}

types::JointArray to_joint_array(const toppra::Vector &values) {
  types::JointArray result{};
  const Eigen::Index count =
      std::min<Eigen::Index>(values.size(), static_cast<Eigen::Index>(types::kJointDoF));
  for (Eigen::Index index = 0; index < count; ++index) {
    result[static_cast<std::size_t>(index)] = values[index];
  }
  return result;
}

bool build_path_positions(const types::Trajectory &traj, const std::vector<std::string> &joint_names,
                          toppra::Vectors &positions, toppra::Vector &path_positions,
                          std::string &err) {
  (void)err;
  (void)joint_names;

  positions.clear();
  positions.reserve(traj.points.size());
  std::vector<double> cumulative;
  cumulative.reserve(traj.points.size());
  cumulative.push_back(0.0);

  for (std::size_t index = 0; index < traj.points.size(); ++index) {
    const auto &point = traj.points[index];
    positions.push_back(to_eigen_vector(point.positions));
    if (index == 0) {
      continue;
    }

    const double segment_length =
        (positions[index] - positions[index - 1]).norm();
    cumulative.push_back(cumulative.back() + std::max(segment_length, kMinSegmentLength));
  }

  path_positions = toppra::Vector(static_cast<Eigen::Index>(cumulative.size()));
  for (Eigen::Index index = 0; index < path_positions.size(); ++index) {
    path_positions[index] = cumulative[static_cast<std::size_t>(index)];
  }
  return true;
}

void fill_limit_vectors(const ToppraLimits &limits, toppra::Vector &velocity_lower,
                        toppra::Vector &velocity_upper, toppra::Vector &accel_lower,
                        toppra::Vector &accel_upper) {
  const Eigen::Index dof = static_cast<Eigen::Index>(limits.joint_names.size());
  velocity_lower.resize(dof);
  velocity_upper.resize(dof);
  accel_lower.resize(dof);
  accel_upper.resize(dof);

  for (Eigen::Index index = 0; index < dof; ++index) {
    const auto &joint_name = limits.joint_names[static_cast<std::size_t>(index)];
    const double max_vel = limits.max_vel.at(joint_name);
    const double max_acc = limits.max_acc.at(joint_name);
    velocity_lower[index] = -max_vel;
    velocity_upper[index] = max_vel;
    accel_lower[index] = -max_acc;
    accel_upper[index] = max_acc;
  }
}

std::unique_ptr<toppra::Parametrizer> make_parametrizer(
    const ToppraLimits &limits, const toppra::GeometricPathPtr &path,
    const toppra::Vector &gridpoints, const toppra::Vector &parametrization) {
  if (limits.use_spline_parametrizer) {
    return std::make_unique<toppra::parametrizer::Spline>(path, gridpoints, parametrization);
  }
  return std::make_unique<toppra::parametrizer::ConstAccel>(path, gridpoints, parametrization);
}

} // namespace

void ToppraLimits::validate() const {
  for (const auto &joint_name : joint_names) {
    const auto vel_it = max_vel.find(joint_name);
    const auto acc_it = max_acc.find(joint_name);
    if (vel_it == max_vel.end() || !std::isfinite(vel_it->second) || vel_it->second <= 0.0) {
      throw std::invalid_argument("Invalid max_vel for joint: " + joint_name);
    }
    if (acc_it == max_acc.end() || !std::isfinite(acc_it->second) || acc_it->second <= 0.0) {
      throw std::invalid_argument("Invalid max_acc for joint: " + joint_name);
    }
  }
}

std::string ToppraLimits::summary() const {
  std::ostringstream oss;
  oss << " ToppraLimits:\n";
  oss << "   - gridpoint_count = " << gridpoint_count << "\n";
  oss << "   - use_spline_parametrizer = " << use_spline_parametrizer << "\n";
  for (const auto &joint_name : joint_names) {
    oss << "   - " << joint_name << ": max_vel = " << max_vel.at(joint_name)
        << ", max_acc = " << max_acc.at(joint_name) << "\n";
  }
  return oss.str();
}

ToppraTimeParameterizer::ToppraTimeParameterizer(const ToppraLimits &limits) : limits_(limits) {
  limits_.validate();
}

bool ToppraTimeParameterizer::compute(const types::Trajectory &geometric_traj,
                                      types::Trajectory &timed_traj, std::string &err) const {
  const std::vector<std::string> &joint_names =
      geometric_traj.joint_names.empty() ? limits_.joint_names : geometric_traj.joint_names;

  toppra::Vectors waypoints;
  toppra::Vector path_positions;
  if (!build_path_positions(geometric_traj, joint_names, waypoints, path_positions, err)) {
    return false;
  }

  toppra::BoundaryCondFull boundary_conditions{
      toppra::BoundaryCond("natural"),
      toppra::BoundaryCond("natural"),
  };
  auto path = std::make_shared<toppra::PiecewisePolyPath>(
      toppra::PiecewisePolyPath::CubicSpline(waypoints, path_positions, boundary_conditions));

  toppra::Vector velocity_lower;
  toppra::Vector velocity_upper;
  toppra::Vector accel_lower;
  toppra::Vector accel_upper;
  fill_limit_vectors(limits_, velocity_lower, velocity_upper, accel_lower, accel_upper);

  toppra::LinearConstraintPtrs constraints;
  constraints.push_back(std::make_shared<toppra::constraint::LinearJointVelocity>(
      velocity_lower, velocity_upper));
  constraints.push_back(std::make_shared<toppra::constraint::LinearJointAcceleration>(
      accel_lower, accel_upper));

  toppra::algorithm::TOPPRA algorithm(constraints, path);
  if (limits_.gridpoint_count > 0) {
    algorithm.setN(limits_.gridpoint_count);
  } else {
    algorithm.setN(0);
  }

  const auto ret = algorithm.computePathParametrization(0.0, 0.0);
  if (ret != toppra::ReturnCode::OK) {
    std::ostringstream oss;
    oss << "TOPPRA failed with code " << static_cast<int>(ret) << ": "
        << algorithm.getErrorMessage();
    err = oss.str();
    return false;
  }

  const auto &data = algorithm.getParameterizationData();
  auto parametrizer = make_parametrizer(limits_, path, data.gridpoints, data.parametrization);
  if (!parametrizer->validate()) {
    err = "TOPPRA parametrizer validation failed";
    return false;
  }

  const toppra::Vector &times = parametrizer->getTimes();
  const toppra::Vectors positions = parametrizer->eval(times, 0);
  const toppra::Vectors velocities = parametrizer->eval(times, 1);
  const toppra::Vectors accelerations = parametrizer->eval(times, 2);

  timed_traj.joint_names = joint_names;
  timed_traj.points.clear();
  timed_traj.points.reserve(static_cast<std::size_t>(times.size()));
  for (Eigen::Index index = 0; index < times.size(); ++index) {
    types::TrajectoryPoint point;
    point.time_from_start = times[index];
    point.positions = to_std_vector(positions[static_cast<std::size_t>(index)]);
    point.velocities = to_joint_array(velocities[static_cast<std::size_t>(index)]);
    point.accelerations = to_joint_array(accelerations[static_cast<std::size_t>(index)]);
    timed_traj.points.push_back(std::move(point));
  }

  return true;
}

} // namespace time_param_set

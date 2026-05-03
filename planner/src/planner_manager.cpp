#include "planner/planner_manager.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace planner {
namespace {

PlannerConfig normalizePlannerConfig(PlannerConfig config) {
  if (config.linear.joint_names.empty()) {
    config.linear.joint_names = config.joints.joint_names;
  }
  if (config.linear.lower_limits.empty()) {
    config.linear.lower_limits = config.joints.lower_limits;
  }
  if (config.linear.upper_limits.empty()) {
    config.linear.upper_limits = config.joints.upper_limits;
  }
  return config;
}

types::GeometryPoint makeGeometryPoint(std::vector<double> positions) {
  types::GeometryPoint point;
  point.positions = std::move(positions);
  return point;
}

}  // namespace

PlannerManager::PlannerManager(const PlannerConfig& config)
    : config_(normalizePlannerConfig(config)),
      ik_solver_(std::make_unique<ik_solver::IKSolver>()),
      joints_planner_(config_.joints),
      linear_planner_(config_.linear, *ik_solver_) {}

bool PlannerManager::planJoints(const JointsRequest& req, types::Trajectory& traj,
                                std::string& err) const {
  std::vector<double> start_positions;
  if (!orderedPositions(req.start_joints, start_positions, err)) {
    return false;
  }

  types::GeometryPath path;
  path.points.push_back(makeGeometryPoint(std::move(start_positions)));

  if (req.use_multi_waypoint_interpolation && !req.waypoints.points.empty()) {
    for (const auto& waypoint : req.waypoints.points) {
      path.points.push_back(makeGeometryPoint(waypoint.positions));
    }
  } else if (req.use_multi_waypoint_interpolation && !req.target_waypoints.empty()) {
    for (const auto& waypoint : req.target_waypoints) {
      path.points.push_back(makeGeometryPoint(waypoint));
    }
  } else {
    path.points.push_back(makeGeometryPoint(req.target_joints));
  }

  path.num_point = static_cast<int>(path.points.size());
  return joints_planner_.plan(path, traj, err);
}

bool PlannerManager::planLinear(const LinearRequest& req, types::Trajectory& traj,
                                std::string& err) const {
  return linear_planner_.plan(req, traj, err);
}

bool PlannerManager::planPose(const PoseRequest& req, types::Trajectory& traj,
                              std::string& err) const {
  std::vector<double> seed_positions;
  if (!orderedPositions(req.start_joints, seed_positions, err)) {
    return false;
  }

  planner::JointsRequest joints_req;
  joints_req.start_joints = req.start_joints;
  joints_req.use_multi_waypoint_interpolation = req.use_multi_waypoint_interpolation;

  for (const auto& pose : req.target_poses) {
    std::vector<double> target_joints;
    if (!solvePoseIk(pose, seed_positions, target_joints, err)) {
      return false;
    }
    joints_req.target_waypoints.push_back(target_joints);
    seed_positions = std::move(target_joints);
  }

  if (!joints_req.target_waypoints.empty()) {
    joints_req.target_joints = joints_req.target_waypoints.back();
  }
  return planJoints(joints_req, traj, err);
}

bool PlannerManager::solvePoseIk(const types::Pose& pose, const std::vector<double>& seed_positions,
                                 std::vector<double>& target_joints, std::string& err) const {
  std::vector<std::vector<double>> solutions;
  if (!ik_solver_->ComputeSortedIKSolutions(pose, seed_positions, config_.joints.lower_limits,
                                            config_.joints.upper_limits, solutions)) {
    err = "ComputeSortedIKSolutions failed";
    return false;
  }
  if (solutions.empty()) {
    err = "no IK solution found";
    return false;
  }
  target_joints = solutions.front();
  return true;
}

bool PlannerManager::orderedPositions(const types::JointState& joint_state,
                                      std::vector<double>& positions, std::string& err) const {
  (void)err;
  std::unordered_map<std::string, double> by_name;
  by_name.reserve(joint_state.names.size());
  for (std::size_t i = 0; i < joint_state.names.size(); ++i) {
    by_name[joint_state.names[i]] = joint_state.positions[i];
  }
  positions.clear();
  positions.reserve(config_.joints.joint_names.size());
  for (const auto& joint_name : config_.joints.joint_names) {
    positions.push_back(by_name[joint_name]);
  }
  return true;
}

}  // namespace planner

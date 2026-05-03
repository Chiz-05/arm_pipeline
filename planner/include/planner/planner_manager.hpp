#pragma once

#include <memory>
#include <string>
#include <vector>

#include "ik_solver.hpp"
#include "planner/joints_planner.hpp"
#include "planner/linear_planner.hpp"
#include "types/types.hpp"

namespace planner {

enum class PlannerOption {
  JOINTS = 0,
  LINEAR = 1,
};

struct PlannerConfig {
  JointsPlannerConfig joints;
  LinearPlannerConfig linear;
  bool enable_time_parameterization{true};
};

struct JointsRequest {
  types::JointState start_joints;
  std::vector<double> target_joints;
  std::vector<std::vector<double>> target_waypoints;
  bool use_multi_waypoint_interpolation{false};
  types::Trajectory waypoints;
};

struct PoseRequest {
  types::JointState start_joints;
  std::vector<types::Pose> target_poses;
  bool use_multi_waypoint_interpolation{true};
};

class PlannerManager {
public:
  explicit PlannerManager(const PlannerConfig& config);

  bool planPose(const PoseRequest& req, types::Trajectory& traj, std::string& err) const;
  bool planJoints(const JointsRequest& req, types::Trajectory& traj, std::string& err) const;
  bool planLinear(const LinearRequest& req, types::Trajectory& traj, std::string& err) const;

private:
  bool solvePoseIk(const types::Pose& pose, const std::vector<double>& seed_positions,
                   std::vector<double>& target_joints, std::string& err) const;
  bool orderedPositions(const types::JointState& joint_state, std::vector<double>& positions,
                        std::string& err) const;

  PlannerConfig config_;
  std::unique_ptr<ik_solver::IKSolver> ik_solver_;
  JointsPlanner joints_planner_;
  LinearPlanner linear_planner_;
};

}  // namespace planner

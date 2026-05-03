#pragma once

#include <Eigen/Geometry>

#include <string>
#include <vector>

#include "ik_solver.hpp"
#include "types/types.hpp"

namespace planner {

struct LinearPlannerConfig {
  double step_length{0.01};
  double max_joint_jump_rad{0.15};
  double max_sample_rotation{0.35};
  int num_sample_rotation{7};
  std::vector<double> lower_limits;
  std::vector<double> upper_limits;
  double alignment_threshold{0.98};
};

struct LinearRequest {
  types::JointState start_joints;
  Eigen::Vector3d direction{0.0, 0.0, 0.0};
  double length{0.0};
  bool direction_in_base_link{true};
};

class LinearPlanner {
public:
  LinearPlanner(const LinearPlannerConfig& config, ik_solver::IKSolver& ik_solver);

  bool plan(const LinearRequest& req, types::Trajectory& traj, std::string& err) const;

private:
  using JointSolutionLayer = std::vector<std::vector<double>>;
  using JointSolutionAllLayers = std::vector<JointSolutionLayer>;

  Eigen::Vector3d selectSampleAxis(const Eigen::Vector3d& direction_base) const;
  types::Pose generateWaypoint(const Eigen::Vector3d& start_position,
                               const Eigen::Quaterniond& start_orientation,
                               const Eigen::Vector3d& direction_base,
                               const Eigen::Vector3d& sample_axis,
                               double distance, double rotation_offset) const;
  bool generateSinglePointSolutions(const Eigen::Vector3d& start_position,
                                    const Eigen::Quaterniond& start_orientation,
                                    const Eigen::Vector3d& direction_base,
                                    const Eigen::Vector3d& sample_axis,
                                    double distance,
                                    const JointSolutionLayer& previous_solutions,
                                    JointSolutionLayer& solutions_at_waypoint,
                                    std::string& err) const;
  bool selectBestPathDp(const JointSolutionAllLayers& solutions_by_waypoint,
                        const std::vector<double>& start_positions,
                        std::vector<std::vector<double>>& best_path,
                        std::string& err) const;
  void buildTrajectory(const std::vector<std::string>& joint_names,
                       const std::vector<double>& start_positions,
                       std::vector<std::vector<double>> best_path,
                       types::Trajectory& traj) const;
  double jacobianCondition(const std::vector<double>& q) const;
  double computeCost(const std::vector<double>& from, const std::vector<double>& to) const;

  LinearPlannerConfig config_;
  ik_solver::IKSolver& ik_solver_;
};

}  // namespace planner

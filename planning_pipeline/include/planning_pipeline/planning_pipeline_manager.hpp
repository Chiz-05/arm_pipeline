#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "collision/collision_checker.hpp"
#include "planner/planner_manager.hpp"
#include "planning_pipeline/joints_pipeline.hpp"
#include "planning_pipeline/linear_pipeline.hpp"
#include "planning_pipeline/pose_pipeline.hpp"
#include "types/types.hpp"

namespace planning_pipeline {

enum class PipelineOption {
  POSE = 0,
  JOINTS = 1,
  LINEAR = 2,
};

struct SolveRequest {
  PipelineOption option{PipelineOption::POSE};
  types::Pose target_pose{};
  Eigen::Vector3d target_vector{0.0, 0.0, 0.0};
  bool target_vector_in_base_link{true};
  double target_length{0.0};
  std::vector<double> target_joints;
  std::vector<std::vector<double>> target_waypoints;
  bool use_multi_waypoint_interpolation{false};
  types::JointState current_joints;
};

struct RepairedSolveRequest {
  SolveRequest request;
  bool use_multi_waypoint_interpolation{false};
  std::size_t point_quantity{0};
  types::Trajectory waypoints;
};

struct SolveResponse {
  bool success{false};
  types::Trajectory trajectory;
  collision::TrajectoryCollisionCheckResult collision;
  std::string err;
};

struct RepairConfig {
  bool enable_repair{true};
  std::size_t target_collision_window{1};
  int backoff_points{3};
  bool enable_target_z_offset{true};
  double initial_target_z_offset{0.0};
  double target_z_offset_step{0.01};
  double max_target_z_offset{0.05};
  bool enable_terminal_retreat{true};
  double terminal_retreat_distance{0.05};
  double max_terminal_retreat_distance{0.15};
  double min_linear_length{0.01};
  bool use_collision_normal{true};
  Eigen::Vector3d default_retreat_direction_base{0.0, 1.0, 0.0};
  std::vector<std::string> terminal_link_names;
};

class RepairStrategy {
public:
  explicit RepairStrategy(const RepairConfig &config);

  bool
  makeRepairRequest(const RepairedSolveRequest &original_req,
                    const types::Trajectory &failed_traj,
                    const collision::TrajectoryCollisionCheckResult &collision,
                    int attempt, RepairedSolveRequest &repaired_req,
                    std::string &err);

private:
  bool repairJointsRequest(
      const RepairedSolveRequest &original_req,
      const types::Trajectory &failed_traj,
      const collision::TrajectoryCollisionCheckResult &collision, int attempt,
      RepairedSolveRequest &repaired_req, std::string &err);
  bool
  repairPoseRequest(const RepairedSolveRequest &original_req,
                    const types::Trajectory &failed_traj,
                    const collision::TrajectoryCollisionCheckResult &collision,
                    int attempt, RepairedSolveRequest &repaired_req,
                    std::string &err);
  bool repairLinearRequest(
      const RepairedSolveRequest &original_req,
      const types::Trajectory &failed_traj,
      const collision::TrajectoryCollisionCheckResult &collision, int attempt,
      RepairedSolveRequest &repaired_req, std::string &err);
  bool getSafeStateBeforeCollision(const types::Trajectory &failed_traj,
                                   std::size_t first_collision_index,
                                   types::JointState &safe_state,
                                   std::string &err) const;
  bool
  isTargetCollision(const collision::TrajectoryCollisionCheckResult &collision,
                    const types::Trajectory &traj) const;
  bool isTerminalCollision(
      const collision::TrajectoryCollisionCheckResult &collision) const;
  bool resolveRetreatDirection(
      const collision::TrajectoryCollisionCheckResult &collision,
      Eigen::Vector3d &direction, std::string &err) const;

  RepairConfig config_;
};

struct PipelineManagerConfig {
  JointsPipelineConfig joints;
  PosePipelineConfig pose;
  LinearPipelineConfig linear;
};

class PlanningPipelineManager {
public:
  PlanningPipelineManager(planner::PlannerManager &planner_manager,
                          collision::CollisionChecker &collision_checker,
                          RepairStrategy &repair_strategy,
                          const PipelineManagerConfig &config);

  bool solve(const SolveRequest &req, SolveResponse &res);

private:
  JointsPipeline joints_pipeline_;
  PosePipeline pose_pipeline_;
  LinearPipeline linear_pipeline_;
};

} // namespace planning_pipeline

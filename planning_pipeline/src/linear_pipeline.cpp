#include "planning_pipeline/planning_pipeline_manager.hpp"

#include <algorithm>
#include <utility>
#include <vector>

namespace planning_pipeline {
namespace {

std::vector<std::vector<double>> trajectoryPositions(const types::Trajectory& traj) {
  std::vector<std::vector<double>> positions;
  positions.reserve(traj.points.size());
  for (const auto& point : traj.points) {
    positions.push_back(point.positions);
  }
  return positions;
}

}  // namespace

LinearPipeline::LinearPipeline(planner::PlannerManager& planner_manager,
                               collision::CollisionChecker& collision_checker,
                               RepairStrategy& repair_strategy,
                               const LinearPipelineConfig& config)
    : planner_manager_(planner_manager),
      collision_checker_(collision_checker),
      repair_strategy_(repair_strategy),
      config_(config) {}

bool LinearPipeline::solve(const SolveRequest& req, SolveResponse& res) {
  res.success = false;
  RepairedSolveRequest current_req;
  current_req.request = req;
  const int max_attempts = std::max(0, config_.max_repair_attempts);
  for (int attempt = 0; attempt <= max_attempts; ++attempt) {
    planner::LinearRequest linear_req;
    linear_req.start_joints = current_req.request.current_joints;
    linear_req.direction = current_req.request.target_vector;
    linear_req.direction_in_base_link = current_req.request.target_vector_in_base_link;
    linear_req.length = current_req.request.target_length;

    types::Trajectory traj;
    if (!planner_manager_.planLinear(linear_req, traj, res.err)) {
      res.success = false;
      return false;
    }

    RepairedSolveRequest repaired_req;
    bool should_retry = false;
    if (!checkTrajectory(current_req, traj, attempt, res, repaired_req, should_retry)) {
      if (should_retry && attempt < max_attempts) {
        current_req = std::move(repaired_req);
        continue;
      }
      return false;
    }

    res.trajectory = std::move(traj);
    res.success = true;
    res.err.clear();
    return true;
  }

  res.success = false;
  res.err = "Pipeline: exceeded max repair attempts";
  return false;
}

bool LinearPipeline::checkTrajectory(const RepairedSolveRequest& current_req,
                                     const types::Trajectory& traj, int attempt,
                                     SolveResponse& res, RepairedSolveRequest& repaired_req,
                                     bool& should_retry) {
  should_retry = false;
  if (!config_.enable_collision_check) {
    return true;
  }

  collision::TrajectoryCollisionCheckResult collision;
  if (collision_checker_.checkTrajectory(trajectoryPositions(traj), collision)) {
    return true;
  }

  res.collision = collision;
  if (!config_.allow_repair) {
    res.success = false;
    res.err = collision.message.empty() ? "trajectory collision detected" : collision.message;
    return false;
  }
  if (!repair_strategy_.makeRepairRequest(current_req, traj, collision, attempt, repaired_req,
                                          res.err)) {
    res.success = false;
    return false;
  }
  should_retry = true;
  return false;
}

}  // namespace planning_pipeline

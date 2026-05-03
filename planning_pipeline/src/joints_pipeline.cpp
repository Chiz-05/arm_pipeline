#include "planning_pipeline/planning_pipeline_manager.hpp"

#include <utility>

namespace planning_pipeline {

JointsPipeline::JointsPipeline(planner::PlannerManager& planner_manager,
                               const JointsPipelineConfig& config)
    : planner_manager_(planner_manager), config_(config) {}

bool JointsPipeline::solve(const SolveRequest& req, SolveResponse& res) {
  res.success = false;

  planner::JointsRequest joints_req;
  joints_req.start_joints = req.current_joints;
  joints_req.target_joints = req.target_joints;
  joints_req.target_waypoints = req.target_waypoints;
  joints_req.use_multi_waypoint_interpolation = req.use_multi_waypoint_interpolation;

  if (!planner_manager_.planJoints(joints_req, res.trajectory, res.err)) {
    return false;
  }

  res.success = true;
  res.err.clear();
  return true;
}

}  // namespace planning_pipeline

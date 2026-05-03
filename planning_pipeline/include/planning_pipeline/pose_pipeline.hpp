#pragma once

#include "collision/collision_checker.hpp"
#include "planner/planner_manager.hpp"

namespace planning_pipeline {

struct SolveRequest;
struct RepairedSolveRequest;
struct SolveResponse;
class RepairStrategy;

struct PosePipelineConfig {
  bool enable_collision_check{true};
  bool allow_repair{true};
  int max_repair_attempts{3};
};

class PosePipeline {
public:
  PosePipeline(planner::PlannerManager& planner_manager,
               collision::CollisionChecker& collision_checker,
               RepairStrategy& repair_strategy,
               const PosePipelineConfig& config);

  bool solve(const SolveRequest& req, SolveResponse& res);

private:
  bool checkTrajectory(const RepairedSolveRequest& current_req, const types::Trajectory& traj,
                       int attempt, SolveResponse& res, RepairedSolveRequest& repaired_req,
                       bool& should_retry);

  planner::PlannerManager& planner_manager_;
  collision::CollisionChecker& collision_checker_;
  RepairStrategy& repair_strategy_;
  PosePipelineConfig config_;
};

}  // namespace planning_pipeline

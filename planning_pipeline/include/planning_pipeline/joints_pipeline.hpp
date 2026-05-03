#pragma once

#include <string>

#include "planner/planner_manager.hpp"

namespace planning_pipeline {

struct SolveRequest;
struct SolveResponse;

struct JointsPipelineConfig {};

class JointsPipeline {
public:
  JointsPipeline(planner::PlannerManager& planner_manager, const JointsPipelineConfig& config);

  bool solve(const SolveRequest& req, SolveResponse& res);

private:
  planner::PlannerManager& planner_manager_;
  JointsPipelineConfig config_;
};

}  // namespace planning_pipeline

#include "planning_pipeline/planning_pipeline_manager.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace planning_pipeline {
namespace {

std::string stripRobotPrefix(const std::string& id) {
  constexpr const char* kPrefix = "robot/";
  if (id.rfind(kPrefix, 0) == 0) {
    return id.substr(std::char_traits<char>::length(kPrefix));
  }
  return id;
}

const collision::CollisionPair* firstCollisionPair(
    const collision::TrajectoryCollisionCheckResult& collision) {
  if (!collision.first_collision_pairs.empty()) {
    return &collision.first_collision_pairs.front();
  }
  if (!collision.collision_pairs.empty()) {
    return &collision.collision_pairs.front();
  }
  return nullptr;
}

}  // namespace

RepairStrategy::RepairStrategy(const RepairConfig& config) : config_(config) {}

bool RepairStrategy::makeRepairRequest(
    const RepairedSolveRequest& original_req, const types::Trajectory& failed_traj,
    const collision::TrajectoryCollisionCheckResult& collision, int attempt,
    RepairedSolveRequest& repaired_req, std::string& err) {
  if (!config_.enable_repair) {
    err = "RepairStrategy: repair is disabled";
    return false;
  }

  switch (original_req.request.option) {
    case PipelineOption::POSE:
      return repairPoseRequest(original_req, failed_traj, collision, attempt, repaired_req, err);
    case PipelineOption::LINEAR:
      return repairLinearRequest(original_req, failed_traj, collision, attempt, repaired_req, err);
    case PipelineOption::JOINTS:
      return repairJointsRequest(original_req, failed_traj, collision, attempt, repaired_req, err);
  }

  err = "RepairStrategy: unsupported pipeline option";
  return false;
}

bool RepairStrategy::repairJointsRequest(
    const RepairedSolveRequest& original_req, const types::Trajectory& failed_traj,
    const collision::TrajectoryCollisionCheckResult& collision, int attempt,
    RepairedSolveRequest& repaired_req, std::string& err) {
  (void)original_req;
  (void)failed_traj;
  (void)collision;
  (void)attempt;
  (void)repaired_req;
  err = "RepairStrategy: joints pipeline repair is not implemented";
  return false;
}

bool RepairStrategy::repairPoseRequest(
    const RepairedSolveRequest& original_req, const types::Trajectory& failed_traj,
    const collision::TrajectoryCollisionCheckResult& collision, int attempt,
    RepairedSolveRequest& repaired_req, std::string& err) {
  if (isTargetCollision(collision, failed_traj)) {
    if (!config_.enable_target_z_offset) {
      err = "RepairStrategy: target pose z offset is disabled";
      return false;
    }
    const double offset =
        config_.initial_target_z_offset + static_cast<double>(std::max(0, attempt)) * config_.target_z_offset_step;
    if (offset > config_.max_target_z_offset) {
      err = "RepairStrategy: target pose z offset exceeded max limit";
      return false;
    }

    repaired_req = original_req;
    repaired_req.request.target_pose.z += offset;
    repaired_req.request.use_multi_waypoint_interpolation = false;
    repaired_req.point_quantity = 0;
    repaired_req.waypoints = types::Trajectory{};
    return true;
  }

  if (!isTerminalCollision(collision)) {
    err = "RepairStrategy: non-terminal link collision requires trying another IK solution";
    return false;
  }
  if (!config_.enable_terminal_retreat) {
    err = "RepairStrategy: terminal retreat is disabled";
    return false;
  }
  if (config_.terminal_retreat_distance < config_.min_linear_length) {
    err = "RepairStrategy: linear repair length below min_linear_length";
    return false;
  }
  if (config_.terminal_retreat_distance > config_.max_terminal_retreat_distance) {
    err = "RepairStrategy: terminal link retreat exceeded max distance";
    return false;
  }

  types::JointState safe_state;
  if (!getSafeStateBeforeCollision(failed_traj, collision.first_collision_index, safe_state, err)) {
    return false;
  }

  Eigen::Vector3d direction;
  if (!resolveRetreatDirection(collision, direction, err)) {
    return false;
  }

  repaired_req = RepairedSolveRequest{};
  repaired_req.request = original_req.request;
  repaired_req.request.option = PipelineOption::LINEAR;
  repaired_req.request.current_joints = std::move(safe_state);
  repaired_req.request.target_vector = direction;
  repaired_req.request.target_vector_in_base_link = true;
  repaired_req.request.target_length = config_.terminal_retreat_distance;
  repaired_req.request.use_multi_waypoint_interpolation = false;
  return true;
}

bool RepairStrategy::repairLinearRequest(
    const RepairedSolveRequest& original_req, const types::Trajectory& failed_traj,
    const collision::TrajectoryCollisionCheckResult& collision, int attempt,
    RepairedSolveRequest& repaired_req, std::string& err) {
  (void)failed_traj;
  (void)collision;
  const double shrink = config_.terminal_retreat_distance * static_cast<double>(std::max(1, attempt + 1));
  const double repaired_length = original_req.request.target_length - shrink;
  if (repaired_length < config_.min_linear_length) {
    err = "RepairStrategy: linear repair length below min_linear_length";
    return false;
  }
  repaired_req = original_req;
  repaired_req.request.target_length = repaired_length;
  return true;
}

bool RepairStrategy::getSafeStateBeforeCollision(const types::Trajectory& failed_traj,
                                                 std::size_t first_collision_index,
                                                 types::JointState& safe_state,
                                                 std::string& err) const {
  (void)err;
  const std::size_t backoff =
      static_cast<std::size_t>(std::max(0, config_.backoff_points));
  const std::size_t safe_index =
      first_collision_index > backoff ? first_collision_index - backoff : 0;
  const auto& point = failed_traj.points[safe_index];
  safe_state.names = failed_traj.joint_names;
  safe_state.positions = point.positions;
  safe_state.velocities = point.velocities;
  safe_state.accelerations = point.accelerations;
  return true;
}

bool RepairStrategy::isTargetCollision(
    const collision::TrajectoryCollisionCheckResult& collision,
    const types::Trajectory& traj) const {
  const std::size_t window = std::max<std::size_t>(1, config_.target_collision_window);
  if (traj.points.size() <= window) {
    return true;
  }
  return collision.first_collision_index >= traj.points.size() - window;
}

bool RepairStrategy::isTerminalCollision(
    const collision::TrajectoryCollisionCheckResult& collision) const {
  if (config_.terminal_link_names.empty()) {
    return false;
  }
  const auto* pair = firstCollisionPair(collision);
  if (pair == nullptr) {
    return false;
  }
  std::unordered_set<std::string> terminal_names(config_.terminal_link_names.begin(),
                                                config_.terminal_link_names.end());
  return terminal_names.count(stripRobotPrefix(pair->first_id)) > 0 ||
         terminal_names.count(stripRobotPrefix(pair->second_id)) > 0;
}

bool RepairStrategy::resolveRetreatDirection(
    const collision::TrajectoryCollisionCheckResult& collision,
    Eigen::Vector3d& direction, std::string& err) const {
  const auto* pair = firstCollisionPair(collision);
  if (config_.use_collision_normal && pair != nullptr && pair->normal.norm() > 1e-6) {
    direction = pair->normal;
    if (pair->first_group == collision::CollisionObjectGroup::Robot) {
      direction = -direction;
    }
  } else {
    direction = config_.default_retreat_direction_base;
  }

  direction.normalize();
  return true;
}

PlanningPipelineManager::PlanningPipelineManager(
    planner::PlannerManager& planner_manager, collision::CollisionChecker& collision_checker,
    RepairStrategy& repair_strategy, const PipelineManagerConfig& config)
    : joints_pipeline_(planner_manager, config.joints),
      pose_pipeline_(planner_manager, collision_checker, repair_strategy, config.pose),
      linear_pipeline_(planner_manager, collision_checker, repair_strategy, config.linear) {}

bool PlanningPipelineManager::solve(const SolveRequest& req, SolveResponse& res) {
  switch (req.option) {
    case PipelineOption::POSE:
      return pose_pipeline_.solve(req, res);
    case PipelineOption::LINEAR:
      return linear_pipeline_.solve(req, res);
    case PipelineOption::JOINTS:
      return joints_pipeline_.solve(req, res);
    default:
      res.success = false;
      res.err = "PlanningPipelineManager: unsupported pipeline option";
      return false;
  }
}

}  // namespace planning_pipeline

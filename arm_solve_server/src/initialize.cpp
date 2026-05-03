#include "arm_solve_server/arm_solve_server.hpp"
#include "log_tools/log.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace arm_solve_server{
void ArmSolveServer::initializePlanningComponents() {
    std::unique_ptr<planner::PlannerManager> new_planner_manager;
    std::unique_ptr<collision::CollisionChecker> new_collision_checker;
    std::unique_ptr<planning_pipeline::RepairStrategy> new_repair_strategy;
    std::unique_ptr<planning_pipeline::PlanningPipelineManager> new_pipeline_manager;
    try {
        LOGI("[arm_solve_server] initializePlanningComponents: create collision checker");
        collision::CollisionSceneOptions collision_options;
        collision_options.max_contacts_per_pair =
            static_cast<std::size_t>(std::max(1, collision_config_.max_contacts_per_pair));
        collision_options.max_pairs =
            static_cast<std::size_t>(std::max(1, collision_config_.max_contacts));
        new_collision_checker = std::make_unique<collision::CollisionChecker>(collision_options);
        std::string collision_error;
        LOGI("[arm_solve_server] initializePlanningComponents: load collision robot model");
        if (!new_collision_checker->loadRobotModel(
                collision_config_.urdf_xml, joint_limits_config_.joint_names,
                planning_config_.ee_link_name, collision_error)) {
            throw std::runtime_error("Arm collision model load failed: " + collision_error);
        }
        LOGI("[arm_solve_server] initializePlanningComponents: warmup placement area visualization");
        if (!new_collision_checker->warmupPlacementAreaVisualization(collision_error)) {
            throw std::runtime_error("Placement area visualization warmup failed: " + collision_error);
        }

        LOGI("[arm_solve_server] initializePlanningComponents: create planner manager");
        planner::PlannerConfig planner_config;
        planner_config.joints.joint_names = joint_limits_config_.joint_names;
        planner_config.joints.max_vel = joint_limits_config_.max_vel;
        planner_config.joints.max_acc = joint_limits_config_.max_acc;
        planner_config.joints.lower_limits = joint_limits_config_.lower_limits;
        planner_config.joints.upper_limits = joint_limits_config_.upper_limits;
        planner_config.joints.sample_dt = planning_config_.min_dt;
        planner_config.linear.joint_names = joint_limits_config_.joint_names;
        planner_config.linear.step_length = planning_config_.sample_step_m;
        planner_config.linear.alignment_threshold = planning_config_.alignment_dot_threshold;
        planner_config.linear.max_joint_jump_rad = planning_config_.max_joint_jump_rad;
        planner_config.linear.max_sample_rotation = planning_config_.max_rotation_rad;
        planner_config.linear.num_sample_rotation = planning_config_.rotation_samples;
        planner_config.linear.lower_limits = joint_limits_config_.lower_limits;
        planner_config.linear.upper_limits = joint_limits_config_.upper_limits;
        planner_config.enable_time_parameterization = true;
        new_planner_manager = std::make_unique<planner::PlannerManager>(planner_config);

        LOGI("[arm_solve_server] initializePlanningComponents: create repair strategy");
        planning_pipeline::RepairConfig repair_config;
        repair_config.enable_repair = true;
        repair_config.terminal_link_names = {planning_config_.ee_link_name};
        new_repair_strategy =
            std::make_unique<planning_pipeline::RepairStrategy>(repair_config);

        LOGI("[arm_solve_server] initializePlanningComponents: create planning pipeline manager");
        planning_pipeline::PipelineManagerConfig pipeline_config;
        pipeline_config.pose.enable_collision_check = true;
        pipeline_config.linear.enable_collision_check = false;
        pipeline_config.pose.allow_repair = repair_config.enable_repair;
        pipeline_config.linear.allow_repair = false;
        pipeline_config.pose.max_repair_attempts = 3;
        pipeline_config.linear.max_repair_attempts = 0;
        new_pipeline_manager =
            std::make_unique<planning_pipeline::PlanningPipelineManager>(
                *new_planner_manager, *new_collision_checker, *new_repair_strategy,
                pipeline_config);
    } catch (const std::exception& e) {
        LOGE("[arm_solve_server] Planning component initialization failed: {}", e.what());
        return;
    } catch (...) {
        LOGE(
            "[arm_solve_server] Planning component initialization failed: unknown "
            "exception");
        return;
    }

    {
        std::scoped_lock<std::mutex> lock(solve_executor_mutex_);
        if (!planner_manager_) {
            planner_manager_ = std::move(new_planner_manager);
        }
        if (!collision_checker_) {
            collision_checker_ = std::move(new_collision_checker);
            clearCollisionMarkersLocked();
            clearCollisionFrameTopicsLocked();
        }
        if (!repair_strategy_) {
            repair_strategy_ = std::move(new_repair_strategy);
        }
        if (!pipeline_manager_) {
            pipeline_manager_ = std::move(new_pipeline_manager);
        }
        if (planner_manager_ && collision_checker_ && repair_strategy_ && pipeline_manager_) {
            LOGI("[arm_solve_server] Planning components initialized");
        }
    }
}
}

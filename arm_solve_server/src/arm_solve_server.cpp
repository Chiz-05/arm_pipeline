#include "arm_solve_server/arm_solve_server.hpp"
#include "engineer_interfaces/action/arm_move.hpp"
#include "math_util/math_util.hpp"
#include "arm_solve_server/validity_check.hpp"
#include "arm_solve_server/assistant_tools.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <rclcpp/logger.hpp>
#include <sstream>
#include <string>
#include <thread>

#include <rclcpp/node_options.hpp>

#include "log_tools/log.hpp"

namespace arm_solve_server {
namespace {

bool configure_solve_request_for_plan_option(
    int option_id, planning_pipeline::SolveRequest& req, std::string& err) {
    switch (static_cast<PlanOption>(option_id)) {
    case PlanOption::POSE:
        req.option = planning_pipeline::PipelineOption::POSE;
        req.use_multi_waypoint_interpolation = false;
        req.target_vector_in_base_link = true;
        return true;
    case PlanOption::JOINTS:
        req.option = planning_pipeline::PipelineOption::JOINTS;
        req.use_multi_waypoint_interpolation = false;
        req.target_vector_in_base_link = true;
        return true;
    case PlanOption::MULTI_JOINTS:
        req.option = planning_pipeline::PipelineOption::JOINTS;
        req.use_multi_waypoint_interpolation = true;
        req.target_vector_in_base_link = true;
        return true;
    case PlanOption::LINEAR:
        req.option = planning_pipeline::PipelineOption::LINEAR;
        req.use_multi_waypoint_interpolation = false;
        req.target_vector_in_base_link = true;
        return true;
    case PlanOption::TCP_LINEAR:
        req.option = planning_pipeline::PipelineOption::LINEAR;
        req.use_multi_waypoint_interpolation = false;
        req.target_vector_in_base_link = false;
        return true;
    default:
        err = "Unsupported plan option: " + std::to_string(option_id);
        return false;
    }
}

// 辅助函数：构建服务端上下文
std::shared_ptr<GoalContext> build_goal_context(
    const ArmMove::Goal& goal, const engineer_interfaces::msg::Joints& current_joints,
    const arm_solve_server::ArmSolveConfig& config) {
    (void)config;
    std::shared_ptr<GoalContext> ctx = std::make_shared<GoalContext>();
    ctx->option_id                   = goal.option_id;
    ctx->req.target_pose.x           = goal.target_pose.x;
    ctx->req.target_pose.y           = goal.target_pose.y;
    ctx->req.target_pose.z           = goal.target_pose.z;
    ctx->req.target_pose.qx          = goal.target_pose.qx;
    ctx->req.target_pose.qy          = goal.target_pose.qy;
    ctx->req.target_pose.qz          = goal.target_pose.qz;
    ctx->req.target_pose.qw          = goal.target_pose.qw;
    ctx->req.target_vector           = {
        static_cast<double>(goal.target_vector.x), static_cast<double>(goal.target_vector.y),
        static_cast<double>(goal.target_vector.z)};
    ctx->req.target_length = goal.target_length;
    ctx->req.target_joints.assign(goal.target_joints.begin(), goal.target_joints.end());
    ctx->req.current_joints.names.reserve(current_joints.joints.size());
    ctx->req.current_joints.positions.reserve(current_joints.joints.size());
    for (std::size_t index = 0; index < current_joints.joints.size(); ++index) {
        const auto& joint = current_joints.joints[index];
        ctx->req.current_joints.names.push_back(joint.name);
        ctx->req.current_joints.positions.push_back(joint.position);
        if (index < types::kJointDoF) {
            ctx->req.current_joints.velocities[index] = joint.velocity;
        }
        ctx->traj.joint_names.push_back(joint.name);
    }
    return ctx;
}

// 辅助函数：构建服务端反馈结果
std::shared_ptr<ArmMove::Result> make_move_result(bool success, const std::string& msg) {
    auto result       = std::make_shared<ArmMove::Result>();
    result->success   = success;
    result->error_msg = msg;
    return result;
}

// 辅助函数：任务状态反馈
void finish_move_goal(
    const std::shared_ptr<GoalHandleArmMove>& gh, bool success, bool canceled,
    const std::string& msg) {
    if (!gh) {
        return;
    }
    auto result = make_move_result(success, msg);
    if (success) {
        gh->succeed(result);
        return;
    }
    if (canceled) {
        gh->canceled(result);
        return;
    }
    gh->abort(result);
}
} // namespace

using namespace std::chrono_literals;

ArmSolveServer::ArmSolveServer(const rclcpp::NodeOptions& options)
    : Node("arm_solve_server", rclcpp::NodeOptions(options))
    , logger_(this->get_logger())
    , server_config_(ArmSolveConfig::Load(*this))
    , planning_config_(ArmPlanningConfig::Load(*this))
    , collision_config_(CollisionConfig::Load(*this))
    , joint_limits_config_(JointLimitsConfig::Load(*this))
    , last_plan_time_(
          this->get_clock()->now()
          - rclcpp::Duration(
              std::chrono::milliseconds(planning_config_.plan_min_interval_ms))) {
    log_tools::init_console_logger("core");
    callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&ArmSolveServer::parameter_callback, this, std::placeholders::_1));

    initializePlanningComponents();
    joint_states_verbose_sub_ = this->create_subscription<engineer_interfaces::msg::Joints>(
        server_config_.joint_states_verbose_topic, rclcpp::QoS(10),
        std::bind(&ArmSolveServer::jointCallBack, this, std::placeholders::_1));

    joint_cmd_pub_ = this->create_publisher<engineer_interfaces::msg::Joints>(
        server_config_.joint_cmd_topic, rclcpp::QoS(10));
    collision_markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/arm/collision_markers", rclcpp::QoS(1).transient_local());

    action_server_ = rclcpp_action::create_server<ArmMove>(
        this, server_config_.arm_action_name,
        std::bind(&ArmSolveServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&ArmSolveServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&ArmSolveServer::handle_accepted, this, std::placeholders::_1));

    LOGI("[ARM_SOLVE_SERVER] started");
    RCLCPP_INFO(this->logger_, "%s", server_config_.summary().c_str());
    RCLCPP_INFO(this->logger_, "%s", planning_config_.summary().c_str());
    RCLCPP_INFO(this->logger_, "%s", collision_config_.summary().c_str());
    RCLCPP_INFO(this->logger_, "%s", joint_limits_config_.summary().c_str());
}

bool ArmSolveServer::areControllersReady() const {
    std::scoped_lock<std::mutex> lock(solve_executor_mutex_);
    return static_cast<bool>(planner_manager_) && static_cast<bool>(collision_checker_)
        && static_cast<bool>(repair_strategy_) && static_cast<bool>(pipeline_manager_);
}

bool ArmSolveServer::planTrajectory(
    int plan_option_id, planning_pipeline::SolveRequest req, types::Trajectory &out_traj, std::string &err,
    const collision::CollisionChecker::CancelCheck &should_cancel) {
    std::scoped_lock<std::mutex> executor_lock(solve_executor_mutex_);
    clearCollisionFrameTopicsLocked();
    const auto now = this->get_clock()->now();
    const auto min_interval =
        rclcpp::Duration(std::chrono::milliseconds(planning_config_.plan_min_interval_ms));
    if (planning_config_.plan_min_interval_ms > 0 && now - last_plan_time_ < min_interval) {
        err = "Planning request throttled by plan_min_interval_ms";
        LOGW("[arm_solve_server] {}", err);
        return false;
    }

    if (should_cancel && should_cancel()) {
        err = "Planning canceled";
        return false;
    }
    if (!pipeline_manager_) {
        err = "PlanningPipelineManager not available";
        return false;
    }
    if (!configure_solve_request_for_plan_option(plan_option_id, req, err)) {
        LOGE("[arm_solve_server] {}", err);
        return false;
    }

    planning_pipeline::SolveResponse solve_res;
    if (!pipeline_manager_->solve(req, solve_res)) {
        err = solve_res.err.empty() ? "Planning pipeline failed" : solve_res.err;
        LOGE("[arm_solve_server] {}", err);
        return false;
    }
    out_traj = std::move(solve_res.trajectory);

    is_complete_trajectory(planning_config_.joint_names, out_traj, err);

    if (out_traj.points.empty()) {
        LOGW("[arm_solve_server] Planning succeeded but trajectory is empty");
    } else {
        const auto &last_point = out_traj.points.back();
        std::ostringstream oss;
        oss << "[arm_solve_server] Last trajectory point joint positions:";
        for (std::size_t index = 0; index < last_point.positions.size(); ++index) {
            oss << ' ';
            if (index < out_traj.joint_names.size()) {
                oss << out_traj.joint_names[index] << '=';
            } else {
                oss << "joint_" << index << '=';
            }
            oss << last_point.positions[index];
        }
        LOGI("{}", oss.str());
    }

    last_plan_time_ = now;
    return true;
}

void ArmSolveServer::jointCallBack(const engineer_interfaces::msg::Joints::SharedPtr msg) {
    std::scoped_lock<std::mutex> lock(current_joints_mutex_);
    current_joints_ = *msg;
}

rclcpp_action::GoalResponse ArmSolveServer::handle_goal(
    const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const ArmMove::Goal> goal) {
    (void)uuid;
    LOGI("[arm_solve_server] Received goal: option_id={}", goal->option_id);

    planning_pipeline::SolveRequest validation_req;
    std::string validation_err;
    if (!configure_solve_request_for_plan_option(goal->option_id, validation_req, validation_err)) {
        LOGW("[arm_solve_server] {}", validation_err);
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (!areControllersReady()) {
        LOGW("[arm_solve_server] Controllers not available");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse
    ArmSolveServer::handle_cancel(const std::shared_ptr<GoalHandleArmMove> gh) {
    LOGI("[arm_solve_server] Cancel requested");
    std::scoped_lock<std::mutex> lock(active_mtx_);

    auto active = active_goal_handle_.lock();
    if (active && active.get() == gh.get() && active_ctx_) {
        active_ctx_->cancel_requested.store(true);
    }
    return rclcpp_action::CancelResponse::ACCEPT;
}

void ArmSolveServer::handle_accepted(const std::shared_ptr<GoalHandleArmMove> gh) {
    auto goal = gh->get_goal();
    engineer_interfaces::msg::Joints current_joints_snapshot;
    {
        std::scoped_lock<std::mutex> lock(current_joints_mutex_);
        current_joints_snapshot = current_joints_;
    }
    auto ctx = build_goal_context(*goal, current_joints_snapshot, server_config_);

    {
        std::scoped_lock<std::mutex> lock(active_mtx_);
        if (active_ctx_) {
            active_ctx_->cancel_requested.store(true);
        }
        active_ctx_         = ctx;
        active_goal_handle_ = gh;
    }

    auto self = std::static_pointer_cast<ArmSolveServer>(shared_from_this());
    std::thread([self, gh, ctx]() { self->execute(gh, ctx); }).detach();
}

void ArmSolveServer::execute(
    const std::shared_ptr<GoalHandleArmMove> gh, const std::shared_ptr<GoalContext>& ctx) {
    const auto cleanup_active_goal = [this, &gh]() {
        std::scoped_lock<std::mutex> lock(active_mtx_);
        auto active = active_goal_handle_.lock();
        if (active && active.get() == gh.get()) {
            active_ctx_.reset();
            active_goal_handle_.reset();
        }
    };

    try {
        if (isCanceled(gh, ctx)) {
            LOGW("[arm_solve_server] Goal canceled before planning");
            finish_move_goal(gh, false, true, "Goal canceled before planning");
            cleanup_active_goal();
            return;
        }

        std::string err;
        types::Trajectory traj_msg;
        const auto should_cancel = [this, gh, ctx]() { return isCanceled(gh, ctx); };
        if (!planTrajectory(ctx->option_id, ctx->req, traj_msg, err, should_cancel)) {
            if (!areControllersReady() && err.empty()) {
                err = "Planning components not available";
                LOGE("[arm_solve_server] {}", err);
            }
            if (isCanceled(gh, ctx)) {
                finish_move_goal(gh, false, true, err.empty() ? "Goal canceled" : err);
            } else {
                finish_move_goal(gh, false, false, err.empty() ? "Planning failed" : err);
            }
            cleanup_active_goal();
            return;
        }

        if (isCanceled(gh, ctx)) {
            LOGW("[arm_solve_server] Goal canceled after planning");
            finish_move_goal(gh, false, true, "Goal canceled");
            cleanup_active_goal();
            return;
        }

        ctx->traj = std::move(traj_msg);
        if (!publishTrajectoryPoints(gh, ctx)) {
            if (isCanceled(gh, ctx)) {
                finish_move_goal(gh, false, true, "Goal canceled during execution");
            } else {
                finish_move_goal(gh, false, false, "Trajectory publish failed");
            }
            cleanup_active_goal();
            return;
        }

        finish_move_goal(gh, true, false, "");
    } catch (const std::exception& e) {
        LOGE("[arm_solve_server] Exception: {}", e.what());
        finish_move_goal(gh, false, false, e.what());
    } catch (...) {
        LOGE("[arm_solve_server] Unknown exception");
        finish_move_goal(gh, false, false, "Unknown exception");
    }
    cleanup_active_goal();
}

bool ArmSolveServer::publishTrajectoryPoints(
    const std::shared_ptr<GoalHandleArmMove> gh, const std::shared_ptr<GoalContext>& ctx) {
    const auto& traj = ctx->traj;

    for (size_t i = 0; i < traj.points.size(); ++i) {
        if (isCanceled(gh, ctx)) {
            LOGW("[arm_solve_server] Goal canceled during trajectory publish");
            return false;
        }

        engineer_interfaces::msg::Joints cmd;
        cmd.header.stamp = now();

        for (size_t j = 0; j < traj.joint_names.size(); ++j) {
            engineer_interfaces::msg::Joint joint;
            joint.header.stamp = cmd.header.stamp;
            joint.name         = traj.joint_names[j];
            joint.position     = traj.points[i].positions[j];
            joint.velocity     = traj.points[i].velocities[j];
            joint.mode = "planned";
            cmd.joints.push_back(joint);
        }

        joint_cmd_pub_->publish(cmd);

        auto fb      = std::make_shared<ArmMove::Feedback>();
        fb->progress = static_cast<float>(i + 1) / traj.points.size();
        gh->publish_feedback(fb);

        if (i + 1 < traj.points.size()) {
            const double dt = traj.points[i + 1].time_from_start - traj.points[i].time_from_start;
            if (dt > 0.0) {
                rclcpp::sleep_for(std::chrono::nanoseconds(static_cast<int64_t>(dt * 1e9)));
            }
        }
    }

    return true;
}

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(arm_solve_server::ArmSolveServer)
} // namespace arm_solve_server

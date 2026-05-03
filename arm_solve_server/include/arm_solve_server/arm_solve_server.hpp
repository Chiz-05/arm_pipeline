#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "rcl_interfaces/msg/set_parameters_result.hpp"

#include "collision/collision_checker.hpp"
#include "engineer_interfaces/action/arm_move.hpp"
#include "engineer_interfaces/msg/joint.hpp"
#include "engineer_interfaces/msg/joints.hpp"
#include "arm_solve_server/arm_solve_server_config.hpp"
#include "planner/planner_manager.hpp"
#include "planning_pipeline/planning_pipeline_manager.hpp"
#include "types/types.hpp"

namespace arm_solve_server {

using ArmMove = engineer_interfaces::action::ArmMove;
using GoalHandleArmMove = rclcpp_action::ServerGoalHandle<ArmMove>;

enum class PlanOption {
  POSE = 0,
  JOINTS = 1,
  MULTI_JOINTS = 2,
  LINEAR = 3,
  TCP_LINEAR = 4,
};

enum class CollisionOption {
  NON_COLLISION = 0,
  PLACEMENT_AREA = 1,
  TECHNOLOGY_CORE = 2,
  ALL_COLLISION = 3,
};

struct CollisionRequest {
  CollisionOption option{CollisionOption::NON_COLLISION};
  types::Point3 center_point{0.0, 0.0, 0.0};
  
};

struct GoalContext {
  int option_id{0};
  planning_pipeline::SolveRequest req;
  std::atomic<bool> cancel_requested{false};
  types::Trajectory traj;
};

class ArmSolveServer : public rclcpp::Node {
public:
  // 构造函数，可选配置
  explicit ArmSolveServer(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  rclcpp::Logger logger_;

  // 参数
  ArmSolveConfig server_config_;
  ArmPlanningConfig planning_config_;
  CollisionConfig collision_config_;
  JointLimitsConfig joint_limits_config_;

  rclcpp::Time last_plan_time_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      callback_handle_;
  rcl_interfaces::msg::SetParametersResult
  parameter_callback(const std::vector<rclcpp::Parameter> &parameters);

  // 通信指针
  rclcpp::Subscription<engineer_interfaces::msg::Joints>::SharedPtr
      joint_states_verbose_sub_;
  rclcpp::Publisher<engineer_interfaces::msg::Joints>::SharedPtr joint_cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr collision_markers_pub_;

  rclcpp_action::Server<ArmMove>::SharedPtr action_server_;

  // 共享变量
  engineer_interfaces::msg::Joints current_joints_;
  std::mutex current_joints_mutex_;

  // 活跃机制
  std::mutex active_mtx_;
  std::weak_ptr<GoalHandleArmMove> active_goal_handle_;
  std::shared_ptr<GoalContext> active_ctx_;

  // 执行器对象
  mutable std::mutex solve_executor_mutex_;
  std::unique_ptr<planner::PlannerManager> planner_manager_;
  std::unique_ptr<collision::CollisionChecker> collision_checker_;
  std::unique_ptr<planning_pipeline::RepairStrategy> repair_strategy_;
  std::unique_ptr<planning_pipeline::PlanningPipelineManager> pipeline_manager_;
  std::vector<rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr> collision_frame_pubs_;
  void initializePlanningComponents();
  bool areControllersReady() const;
  bool planTrajectory(int plan_option_id, planning_pipeline::SolveRequest req, types::Trajectory &out_traj, std::string &err,
                      const collision::CollisionChecker::CancelCheck &should_cancel = {});
  bool setPlacementAreaPose(const types::Pose &pose, std::string &err);
  void publishCollisionMarkersLocked();
  void clearCollisionMarkersLocked();
  void clearCollisionFrameTopicsLocked();
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr ensureCollisionFramePublisherLocked(
      std::size_t frame_index);

  // 回调获取当前关节角
  void jointCallBack(const engineer_interfaces::msg::Joints::SharedPtr msg);

  // 请求处理
  rclcpp_action::GoalResponse
  handle_goal(const rclcpp_action::GoalUUID &uuid,
              std::shared_ptr<const ArmMove::Goal> goal);
  rclcpp_action::CancelResponse
  handle_cancel(const std::shared_ptr<GoalHandleArmMove> gh);
  void handle_accepted(const std::shared_ptr<GoalHandleArmMove> gh);

  // 运行服务端程序
  void execute(const std::shared_ptr<GoalHandleArmMove> gh,
               const std::shared_ptr<GoalContext> &ctx);

  // 发布结果
  bool publishTrajectoryPoints(const std::shared_ptr<GoalHandleArmMove> gh,
                               const std::shared_ptr<GoalContext> &ctx);

public:
  bool upsertExternalCollisionObject(collision::CollisionObjectSpec spec, std::string& err);
  bool removeExternalCollisionObject(const std::string& id);
  void clearExternalCollisionWorld();

  // 客户端请求状态判断
  inline bool isCanceled(const std::shared_ptr<GoalHandleArmMove> &gh,
                         const std::shared_ptr<GoalContext> &ctx) const {
    return (gh && gh->is_canceling()) || (ctx && ctx->cancel_requested.load());
  }
};

} // namespace arm_solve_server

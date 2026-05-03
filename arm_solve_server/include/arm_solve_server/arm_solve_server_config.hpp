#pragma once

#include <map>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <urdf/model.h>
#include <vector>

#include "robot_config/robot_config.hpp"

namespace arm_solve_server {

struct ArmSolveConfig : public params_utils::JointResetConfig {
    std::string arm_action_name{"move_arm"};

    static ArmSolveConfig Load(rclcpp::Node& node);
    void validate() const;
    std::string summary() const;
};

struct ArmPlanningConfig : public params_utils::JointResetConfig {
    int plan_min_interval_ms{0};
    std::string planning_frame_id{"base_link"};
    std::string ee_link_name{"tcp_link"};

    double nominal_joint_speed{1.0};
    double min_dt{0.005};
    bool use_vision_target_vector{true};
    double sample_step_m{0.005};
    double alignment_dot_threshold{0.98};
    double max_joint_jump_rad{0.15};
    double max_rotation_rad{0.35};
    int rotation_samples{7};
    std::string reference_link{"base_link"};
    double joints_max_step_rad{0.1};

    static ArmPlanningConfig Load(rclcpp::Node& node);

    void validate() const;
    std::string summary() const;
};

struct JointLimitsConfig : public params_utils::JointResetConfig {
    std::map<std::string, double> max_vel;
    std::map<std::string, double> max_acc;
    std::vector<double> lower_limits;
    std::vector<double> upper_limits;

    static JointLimitsConfig Load(rclcpp::Node& node);

    void validate() const;

    std::string summary() const;
};

struct CollisionConfig {
    int max_contacts{8};
    int max_contacts_per_pair{1};

    std::string urdf_xml;

    static CollisionConfig Load(rclcpp::Node& node);

    void validate() const;
    std::string summary() const;
};
} // namespace arm_solve_server

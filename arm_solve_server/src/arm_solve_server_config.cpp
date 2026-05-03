#include "arm_solve_server/arm_solve_server_config.hpp"

#include <cmath>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "robot_config/core/params.hpp"

namespace arm_solve_server {

ArmSolveConfig ArmSolveConfig::Load(rclcpp::Node& node) {
    ArmSolveConfig cfg;

    params_utils::JointResetConfig::Load(node, cfg);

    using params_utils::detail::declare_get_checked;

    declare_get_checked(
        node, "arm_action_name", cfg.arm_action_name,
        [](const std::string v) { return !v.empty(); }, "must not be empty");

    cfg.validate();
    return cfg;
}

void ArmSolveConfig::validate() const { params_utils::JointResetConfig::validate(); }

std::string ArmSolveConfig::summary() const {
    std::ostringstream oss;
    oss << "=========\n";
    oss << " ArmSolveServer Configuration\n\n";
    oss << " Service:\n";
    oss << "   - arm_action_name        : " << arm_action_name << "\n\n";
    oss << params_utils::JointResetConfig::summary();
    oss << "=========\n";
    return oss.str();
}

ArmPlanningConfig ArmPlanningConfig::Load(rclcpp::Node& node) {
    ArmPlanningConfig cfg;
    params_utils::JointResetConfig::Load(node, cfg);

    using params_utils::detail::declare_get;
    using params_utils::detail::declare_get_checked;

    declare_get_checked(
        node, "plan_min_interval_ms", cfg.plan_min_interval_ms,
        [](const double v) { return v >= 0; }, "must be a non-negative number");
    declare_get_checked(
        node, "nominal_joint_speed", cfg.nominal_joint_speed, [](const double v) { return v > 0; },
        "must be a positive number");
    declare_get_checked(
        node, "min_dt", cfg.min_dt, [](const double v) { return v > 0; },
        "must be a positive number");
    declare_get(node, "use_vision_target_vector", cfg.use_vision_target_vector);
    declare_get_checked(
        node, "sample_step_m", cfg.sample_step_m, [](const double v) { return v > 0; },
        "must be a positive number");
    declare_get_checked(
        node, "alignment_dot_threshold", cfg.alignment_dot_threshold,
        [](const double v) { return v >= 0.0 && v <= 1.0; }, "must be in [0, 1]");
    declare_get_checked(
        node, "max_joint_jump_rad", cfg.max_joint_jump_rad, [](const double v) { return v > 0.0; },
        "must be a positive number");
    declare_get_checked(
        node, "max_rotation_rad", cfg.max_rotation_rad, [](const double v) { return v >= 0.0; },
        "must be a non-negative number");
    declare_get_checked(
        node, "rotation_samples", cfg.rotation_samples, [](const double v) { return v > 0.0; },
        "must be a positive number");
    declare_get_checked(
        node, "reference_link", cfg.reference_link, [](const std::string& v) { return !v.empty(); },
        "must be a non-empty string");
    declare_get_checked(
        node, "joints_max_step_rad", cfg.joints_max_step_rad, [](const double v) { return v > 0; },
        "must be a positive number");
    cfg.validate();
    return cfg;
}

void ArmPlanningConfig::validate() const {
    params_utils::JointResetConfig::validate();
}

std::string ArmPlanningConfig::summary() const {
    std::ostringstream oss;
    oss << "=========\n";
    oss << " Arm Planning Configuration\n\n";
    oss << params_utils::JointResetConfig::summary();
    oss << " Planning:\n";
    oss << "   - plan_min_interval_ms            : " << plan_min_interval_ms << "\n";
    oss << "   - nominal_joint_speed             : " << nominal_joint_speed << "\n";
    oss << "   - min_dt                          : " << min_dt << "\n";
    oss << "   - use_vision_target_vector        : " << use_vision_target_vector << "\n";
    oss << "   - sample_step_m                   : " << sample_step_m << "\n";
    oss << "   - alignment_dot_threshold         : " << alignment_dot_threshold << "\n";
    oss << "   - max_joint_jump_rad              : " << max_joint_jump_rad << "\n";
    oss << "   - max_rotation_rad                : " << max_rotation_rad << "\n";
    oss << "   - rotation_samples                : " << rotation_samples << "\n";
    oss << "   - reference_link                  : " << reference_link << "\n";
    oss << "   - joints_max_step_rad             : " << joints_max_step_rad << "\n";
    oss << "=========\n";
    return oss.str();
}

CollisionConfig CollisionConfig::Load(rclcpp::Node& node) {
    CollisionConfig cfg;

    using params_utils::detail::declare_get;
    using params_utils::detail::declare_get_checked;

    declare_get_checked(
        node, "max_contacts", cfg.max_contacts, [](const double v) { return v > 0; },
        "must be a positive number");
    declare_get_checked(
        node, "max_contacts_per_pair", cfg.max_contacts_per_pair,
        [](const double v) { return v > 0; }, "must be a positive number");
    declare_get_checked(
        node, "urdf_xml", cfg.urdf_xml, [](const std::string& v) { return !v.empty(); },
        "must not be empty");
    cfg.validate();
    return cfg;
}

void CollisionConfig::validate() const {
    if (max_contacts <= 0) {
        throw std::invalid_argument("CollisionConfig.max_contacts must be positive");
    }
    if (max_contacts_per_pair <= 0) {
        throw std::invalid_argument("CollisionConfig.max_contacts_per_pair must be positive");
    }
    if (urdf_xml.empty()) {
        throw std::invalid_argument("CollisionConfig.urdf_xml must not be empty");
    }
}

std::string CollisionConfig::summary() const {
    std::ostringstream oss;
    oss << "=========\n";
    oss << " Collision Configuration\n\n";
    oss << " Collision:\n";
    oss << "   - max_contacts                    : " << max_contacts << "\n";
    oss << "   - max_contacts_per_pair           : " << max_contacts_per_pair << "\n";
    oss << "   - urdf_xml_size                   : " << urdf_xml.size() << "\n";
    oss << "=========\n";
    return oss.str();
}

JointLimitsConfig JointLimitsConfig::Load(rclcpp::Node& node) {
    JointLimitsConfig cfg;
    std::string urdf_xml;
    using params_utils::detail::declare_get_checked;

    params_utils::JointResetConfig::Load(node, cfg);
    declare_get_checked(
        node, "urdf_xml", urdf_xml, [](const std::string& v) { return !v.empty(); },
        "must not be empty");

    urdf::Model urdf_model;
    if (!urdf_model.initString(urdf_xml)) {
        throw std::runtime_error("Failed to parse urdf_xml for joint position limits");
    }

    cfg.lower_limits.assign(cfg.joint_names.size(), 0.0);
    cfg.upper_limits.assign(cfg.joint_names.size(), 0.0);

    for (const auto& joint_name : cfg.joint_names) {
        declare_get_checked(
            node, joint_name + ".max_vel", cfg.max_vel[joint_name],
            [](const auto& v) { return std::isfinite(v); }, "must be a finite value");
        declare_get_checked(
            node, joint_name + ".max_acc", cfg.max_acc[joint_name],
            [](const auto& v) { return std::isfinite(v); }, "must be a finite value");
    }

    for (std::size_t index = 0; index < cfg.joint_names.size(); ++index) {
        const auto& joint_name = cfg.joint_names[index];
        const auto joint       = urdf_model.getJoint(joint_name);
        if (!joint) {
            throw std::runtime_error("Joint not found in urdf_xml: " + joint_name);
        }
        if (joint->type == urdf::Joint::CONTINUOUS) {
            cfg.lower_limits[index] = -std::numeric_limits<double>::infinity();
            cfg.upper_limits[index] = std::numeric_limits<double>::infinity();
            continue;
        }
        if (!joint->limits) {
            throw std::runtime_error("Joint limits missing in urdf_xml for joint: " + joint_name);
        }
        cfg.lower_limits[index] = joint->limits->lower;
        cfg.upper_limits[index] = joint->limits->upper;
    }
    return cfg;
}

void JointLimitsConfig::validate() const {
    params_utils::JointResetConfig::validate();
    for (const auto& joint_name : joint_names) {
        if (max_vel.find(joint_name) == max_vel.end()) {
            throw std::invalid_argument("Missing velocity limit for joint: " + joint_name);
        }
        if (max_acc.find(joint_name) == max_acc.end()) {
            throw std::invalid_argument("Missing acceleration limit for joint: " + joint_name);
        }
    }
}

std::string JointLimitsConfig::summary() const {
    std::ostringstream oss;
    oss << " Joint Limits:\n";
    oss << params_utils::JointResetConfig::summary();
    for (std::size_t index = 0; index < joint_names.size(); ++index) {
        const auto& joint_name = joint_names[index];
        oss << "   - " << joint_name << ":\n";
        oss << "       max_vel = " << max_vel.at(joint_name) << "\n";
        oss << "       max_acc = " << max_acc.at(joint_name) << "\n";
        oss << "       lower_limit = " << lower_limits.at(index) << "\n";
        oss << "       upper_limit = " << upper_limits.at(index) << "\n";
    }
    oss << "\n";
    return oss.str();
}
} // namespace arm_solve_server

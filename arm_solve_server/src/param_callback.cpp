#include "arm_solve_server/arm_solve_server.hpp"
#include "log_tools/log.hpp"

namespace arm_solve_server {

rcl_interfaces::msg::SetParametersResult
    ArmSolveServer::parameter_callback(const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto& parameter : parameters) {

        // 不支持动态参数回调
        const auto& name = parameter.get_name();
        if (name == "arm_action_name" || name == "joint_states_verbose_topic"
            || name == "joint_cmd_topic" || name == "joint_names" || name == "joint_count") {
            result.successful = false;
            result.reason     = "runtime update is not supported for ArmSolveServer transport "
                                "parameters";
            return result;
        }

        // joints_max_step_rad
        if (name == "joints_max_step_rad") {
            const auto type = parameter.get_type();
            const double value = type == rclcpp::ParameterType::PARAMETER_INTEGER
                                   ? static_cast<double>(parameter.as_int())
                                   : parameter.as_double();

            planning_config_.joints_max_step_rad = value;
            LOGI("[arm_solve_server] Updated joints_max_step_rad to {}", value);
        }

        // nominal_joint_speed
        if (name == "nominal_joint_speed") {
            const auto type = parameter.get_type();
            const double value = type == rclcpp::ParameterType::PARAMETER_INTEGER
                                   ? static_cast<double>(parameter.as_int())
                                   : parameter.as_double();

            planning_config_.nominal_joint_speed = value;
            LOGI("[arm_solve_server] Updated nominal_joint_speed to {}", value);
        }

        //   joint_limits
        for (const auto& joint_name : joint_limits_config_.joint_names) {
            if (name == joint_name + ".max_vel") {
                const auto type = parameter.get_type();
                if (type != rclcpp::ParameterType::PARAMETER_DOUBLE
                    && type != rclcpp::ParameterType::PARAMETER_INTEGER) {
                    result.successful = false;
                    result.reason     = joint_name + ".max_vel must be a numeric value";
                    return result;
                }

                const double value = type == rclcpp::ParameterType::PARAMETER_INTEGER
                                       ? static_cast<double>(parameter.as_int())
                                       : parameter.as_double();
                if (!std::isfinite(value)) {
                    result.successful = false;
                    result.reason     = joint_name + ".max_vel must be a finite value";
                    return result;
                }
                joint_limits_config_.max_vel[joint_name] = value;
            }

            if (name == joint_name + ".max_acc") {
                const auto type = parameter.get_type();
                if (type != rclcpp::ParameterType::PARAMETER_DOUBLE
                    && type != rclcpp::ParameterType::PARAMETER_INTEGER) {
                    result.successful = false;
                    result.reason     = joint_name + ".max_acc must be a numeric value";
                    return result;
                }

                const double value = type == rclcpp::ParameterType::PARAMETER_INTEGER
                                       ? static_cast<double>(parameter.as_int())
                                       : parameter.as_double();
                if (!std::isfinite(value)) {
                    result.successful = false;
                    result.reason     = joint_name + ".max_acc must be a finite value";
                    return result;
                }
                joint_limits_config_.max_acc[joint_name] = value;
            }
        }
    }
    return result;
}
} // namespace arm_solve_server

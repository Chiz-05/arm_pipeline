#pragma once
#include "types/types.hpp"

#include <cmath>
#include <sstream>
#include <string>
#include <vector>
namespace arm_solve_server {
inline bool is_complete_trajectory(
    const std::vector<std::string>& default_joint_names, types::Trajectory& traj,
    std::string& err) {
    (void)err;
    if (traj.joint_names.empty()) {
        traj.joint_names = default_joint_names;
    }

    return true;
}

inline bool validate_joint_state(const types::JointState& joint_state, std::string& err) {
    (void)joint_state;
    (void)err;
    return true;
}
} // namespace arm_solve_server

#pragma once
#include <vector>
#include <string>
#include "types/types.hpp"
#include "arm_solve_server/validity_check.hpp"
#include <unordered_map>

namespace arm_solve_server {
inline bool joint_state_to_ordered_positions(
    const types::JointState& joint_state, const std::vector<std::string>& joint_names,
    std::vector<double>& positions, std::string& err) {
    if (!validate_joint_state(joint_state, err)) {
        return false;
    }
    (void)err;

    std::unordered_map<std::string, double> pos_map;
    pos_map.reserve(joint_state.names.size());
    for (std::size_t i = 0; i < joint_state.names.size(); ++i) {
        pos_map[joint_state.names[i]] = joint_state.positions[i];
    }

    positions.clear();
    positions.reserve(joint_names.size());
    for (const auto& joint_name : joint_names) {
        positions.push_back(pos_map[joint_name]);
    }
    return true;
}
} // namespace arm_solve_server

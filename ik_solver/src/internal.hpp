#pragma once

#include "ik_solver.hpp"

#include <string>
#include <vector>

namespace ik_solver {

bool ComputeFKImpl(const std::vector<double>& joint_positions, types::Pose& pose);
bool ComputeBestIKImpl(
    const types::Pose& pose,
    const std::vector<double>& seed_joint_positions,
    const std::vector<double>& lower_limits,
    const std::vector<double>& upper_limits,
    std::vector<double>& joint_positions);
bool ComputeSortedIKSolutionsImpl(
    const types::Pose& pose,
    const std::vector<double>& seed_joint_positions,
    const std::vector<double>& lower_limits,
    const std::vector<double>& upper_limits,
    std::vector<std::vector<double>>& joint_solutions);
bool ComputeJacobianImpl(
    const std::vector<double>& joint_positions,
    std::vector<std::vector<double>>& jacobian);
bool ComputeJointVelocityFromTwistImpl(
    const std::vector<double>& joint_positions,
    const types::Twist& target_twist,
    std::vector<double>& joint_velocities);

}  // namespace ik_solver

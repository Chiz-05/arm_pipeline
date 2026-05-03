#include "ik_solver.hpp"

#include "internal.hpp"

#include <utility>

namespace ik_solver {

class IKSolver::Impl {
};

IKSolver::IKSolver() : impl_(std::make_unique<Impl>()) {}

IKSolver::~IKSolver() = default;

IKSolver::IKSolver(IKSolver&&) noexcept = default;

IKSolver& IKSolver::operator=(IKSolver&&) noexcept = default;

bool IKSolver::ComputeFK(const std::vector<double>& joint_positions, types::Pose& pose) const {
  return ComputeFKImpl(joint_positions, pose);
}

bool IKSolver::ComputeBestIK(
    const types::Pose& pose,
    const std::vector<double>& seed_joint_positions,
    const std::vector<double>& lower_limits,
    const std::vector<double>& upper_limits,
    std::vector<double>& joint_positions) const {
  return ComputeBestIKImpl(pose, seed_joint_positions, lower_limits, upper_limits, joint_positions);
}

bool IKSolver::ComputeSortedIKSolutions(
    const types::Pose& pose,
    const std::vector<double>& seed_joint_positions,
    const std::vector<double>& lower_limits,
    const std::vector<double>& upper_limits,
    std::vector<std::vector<double>>& joint_solutions) const {
  return ComputeSortedIKSolutionsImpl(
      pose, seed_joint_positions, lower_limits, upper_limits, joint_solutions);
}

bool IKSolver::ComputeJacobian(
    const std::vector<double>& joint_positions,
    std::vector<std::vector<double>>& jacobian) const {
  return ComputeJacobianImpl(joint_positions, jacobian);
}

bool IKSolver::ComputeJointVelocityFromTwist(
    const std::vector<double>& joint_positions,
    const types::Twist& target_twist,
    std::vector<double>& joint_velocities) const {
  return ComputeJointVelocityFromTwistImpl(joint_positions, target_twist, joint_velocities);
}

}  // namespace ik_solver

#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "types/types.hpp"

namespace ik_solver {

class IKSolver {
public:
  static constexpr std::size_t kJointCount = 6;

  IKSolver();
  ~IKSolver();

  IKSolver(IKSolver&&) noexcept;  // 移动构造函数存在,并且不抛出异常
  IKSolver& operator=(IKSolver&&) noexcept;  // 移动复制运算符

  IKSolver(const IKSolver&) = delete;  // 拷贝构造函数禁用
  IKSolver& operator=(const IKSolver&) = delete;  // 拷贝复制运算符禁用

  // FK
  bool ComputeFK(const std::vector<double>& joint_positions, types::Pose& pose) const;
  // IK
  bool ComputeBestIK(
      const types::Pose& pose,
      const std::vector<double>& seed_joint_positions,
      const std::vector<double>& lower_limits,
      const std::vector<double>& upper_limits,
      std::vector<double>& joint_positions) const;
  bool ComputeSortedIKSolutions(
      const types::Pose& pose,
      const std::vector<double>& seed_joint_positions,
      const std::vector<double>& lower_limits,
      const std::vector<double>& upper_limits,
      std::vector<std::vector<double>>& joint_solutions) const;
  bool ComputeJacobian(
      const std::vector<double>& joint_positions,
      std::vector<std::vector<double>>& jacobian) const;
  bool ComputeJointVelocityFromTwist(
      const std::vector<double>& joint_positions,
      const types::Twist& target_twist,
      std::vector<double>& joint_velocities) const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ik_solver

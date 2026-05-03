#include "internal.hpp"

#define IKFAST_HAS_LIBRARY
#include "ikfast.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <vector>

namespace ik_solver {
namespace {

constexpr std::size_t kTranslationSize = 3;
constexpr std::size_t kRotationSize = 9;
constexpr std::size_t kJointCount = IKSolver::kJointCount;

bool NormalizeQuaternion(Eigen::Quaterniond& quaternion) {
  quaternion.normalize();
  return true;
}

void RotationMatrixToPose(const IkReal* translation, const IkReal* rotation, types::Pose& pose) {
  Eigen::Matrix3d rotation_matrix;
  rotation_matrix << rotation[0], rotation[1], rotation[2], rotation[3], rotation[4], rotation[5], rotation[6],
      rotation[7], rotation[8];

  Eigen::Quaterniond quaternion(rotation_matrix);
  quaternion.normalize();

  pose.x = translation[0];
  pose.y = translation[1];
  pose.z = translation[2];
  pose.qx = quaternion.x();
  pose.qy = quaternion.y();
  pose.qz = quaternion.z();
  pose.qw = quaternion.w();
}

bool PoseToRotationMatrix(const types::Pose& pose, IkReal* translation, IkReal* rotation) {
  Eigen::Quaterniond quaternion(pose.qw, pose.qx, pose.qy, pose.qz);
  if (!NormalizeQuaternion(quaternion)) {
    return false;
  }

  const Eigen::Matrix3d rotation_matrix = quaternion.toRotationMatrix();

  translation[0] = pose.x;
  translation[1] = pose.y;
  translation[2] = pose.z;

  rotation[0] = rotation_matrix(0, 0);
  rotation[1] = rotation_matrix(0, 1);
  rotation[2] = rotation_matrix(0, 2);
  rotation[3] = rotation_matrix(1, 0);
  rotation[4] = rotation_matrix(1, 1);
  rotation[5] = rotation_matrix(1, 2);
  rotation[6] = rotation_matrix(2, 0);
  rotation[7] = rotation_matrix(2, 1);
  rotation[8] = rotation_matrix(2, 2);
  return true;
}

double DistanceToSeed(const std::vector<double>& solution, const std::vector<double>& seed) {
  double distance = 0.0;
  for (std::size_t index = 0; index < solution.size(); ++index) {
    distance += std::abs(solution[index] - seed[index]);
  }
  return distance;
}

bool IsWithinLimits(
    const std::vector<double>& solution,
    const std::vector<double>& lower_limits,
    const std::vector<double>& upper_limits) {
  for (std::size_t index = 0; index < solution.size(); ++index) {
    if (solution[index] < lower_limits[index] || solution[index] > upper_limits[index]) {
      return false;
    }
  }
  return true;
}

bool ComputeRawIKSolutions(const types::Pose& pose, std::vector<std::vector<double>>& joint_solutions) {
  IkReal translation[kTranslationSize] = {};
  IkReal rotation[kRotationSize] = {};
  if (!PoseToRotationMatrix(pose, translation, rotation)) {
    return false;
  }

  ikfast::IkSolutionList<IkReal> solutions;
  const IkReal* free_parameters = nullptr;
  if (!ComputeIk(translation, rotation, free_parameters, solutions) || solutions.GetNumSolutions() == 0) {
    return false;
  }

  joint_solutions.clear();
  joint_solutions.reserve(solutions.GetNumSolutions());
  std::vector<IkReal> free_values;
  for (std::size_t index = 0; index < solutions.GetNumSolutions(); ++index) {
    std::vector<double> solution(kJointCount, 0.0);
    solutions.GetSolution(index).GetSolution(solution, free_values);
    joint_solutions.push_back(std::move(solution));
  }

  return !joint_solutions.empty();
}

}  // namespace

bool ComputeFKImpl(const std::vector<double>& joint_positions, types::Pose& pose) {
  IkReal translation[kTranslationSize] = {};
  IkReal rotation[kRotationSize] = {};
  ComputeFk(joint_positions.data(), translation, rotation);
  RotationMatrixToPose(translation, rotation, pose);
  return true;
}

// IK Impl
bool ComputeBestIKImpl(
    const types::Pose& pose,  // 目标末端位姿
    const std::vector<double>& seed_joint_positions,  // 
    const std::vector<double>& lower_limits,  // 关节下限
    const std::vector<double>& upper_limits,  // 关节上限
    std::vector<double>& joint_positions) {   // 输出IK解
  std::vector<std::vector<double>> joint_solutions;
  if (!ComputeSortedIKSolutionsImpl(pose, seed_joint_positions, lower_limits, upper_limits, joint_solutions) ||
      joint_solutions.empty()) {
    return false;
  }

  joint_positions = joint_solutions.front();
  return true;
}

bool ComputeSortedIKSolutionsImpl(
    const types::Pose& pose,
    const std::vector<double>& seed_joint_positions,
    const std::vector<double>& lower_limits,
    const std::vector<double>& upper_limits,
    std::vector<std::vector<double>>& joint_solutions) {
  std::vector<std::vector<double>> all_joint_solutions;
  if (!ComputeRawIKSolutions(pose, all_joint_solutions)) {
    return false;
  }

  joint_solutions.clear();
  joint_solutions.reserve(all_joint_solutions.size());
  for (const auto& solution : all_joint_solutions) {
    if (IsWithinLimits(solution, lower_limits, upper_limits)) {
      joint_solutions.push_back(solution);
    }
  }

  std::sort(
      joint_solutions.begin(),
      joint_solutions.end(),
      [&seed_joint_positions](const std::vector<double>& left, const std::vector<double>& right) {
        return DistanceToSeed(left, seed_joint_positions) < DistanceToSeed(right, seed_joint_positions);
      });

  return !joint_solutions.empty();
}

bool ComputeJacobianImpl(
    const std::vector<double>& joint_positions,
    std::vector<std::vector<double>>& jacobian) {
  (void)joint_positions;
  jacobian.clear();
  return false;
}

bool ComputeJointVelocityFromTwistImpl(
    const std::vector<double>& joint_positions,
    const types::Twist& target_twist,
    std::vector<double>& joint_velocities) {
  (void)joint_positions;
  (void)target_twist;
  joint_velocities.clear();
  return false;
}

}  // namespace ik_solver

// hpp
#include "calculator/cost_func.hpp"

// C++
#include <cmath>
#include <limits>

// Eigen
// Singular Value Decomposition
#include <Eigen/SVD>  // 奇异值分解算法 

#include "log_tools/log.hpp"

namespace calculator
{
namespace
{
//雅可比矩阵条件数计算代价
double jacobian_condition(ik_solver::IKSolver& ik_solver, const std::vector<double>& q)
{
  std::vector<std::vector<double>> jacobian;
  if (!ik_solver.ComputeJacobian(q, jacobian))
  {
    return 1e9;
  }

  Eigen::MatrixXd J(6, static_cast<Eigen::Index>(q.size()));
  for (std::size_t row = 0; row < jacobian.size(); ++row)
  {
    for (std::size_t col = 0; col < jacobian[row].size(); ++col)
    {
      J(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) = jacobian[row][col];
    }
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
  auto singular_values = svd.singularValues();  //奇异值

  const double smin = singular_values.minCoeff();
  const double smax = singular_values.maxCoeff();
  if (smin < 1e-8)
  {
    return 1e9;
  }
  return smax / smin;  //返回条件数
}

//关节空间距离计算连续性代价
double joint_distance_l2(const std::vector<double>& a, const std::vector<double>& b)
{
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i)
  {
    const double d = a[i] - b[i];
    sum += d * d;
  }
  return std::sqrt(sum);  //返回欧几里得距离
}

}  // namespace

CostFunc::CostFunc(ik_solver::IKSolver* ik_solver, const CostOptions& options)
  : ik_solver_(ik_solver), options_(options)
{
}

double CostFunc::compute(const std::vector<double>& q_from, const std::vector<double>& q_to) const
{
  const double continuity_cost = joint_distance_l2(q_from, q_to);
  const double cond = jacobian_condition(*ik_solver_, q_to);
  const double cond_penalty =
      (cond > options_.hard_condition_threshold) ? options_.hard_penalty : (cond * options_.condition_weight);

  return options_.continuity_weight * continuity_cost + cond_penalty;
}

}  // namespace calculator

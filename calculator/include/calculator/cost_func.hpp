#pragma once

#include <sstream>
#include <string>
#include <vector>

#include "ik_solver.hpp"

/*
    规划层的代价函数设计
    通过计算雅可比矩阵条件数和关节空间距离来评估路径点之间的连续性和可行性
*/

namespace calculator {

struct CostOptions {
  double continuity_weight{0.7};            // 连续性权重
  double condition_weight{0.4};             // 雅可比条件数权重（放宽）
  double hard_condition_threshold{2000.0};  // 雅可比条件数阈值（放宽）
  double hard_penalty{1e2};                 // 超阈值惩罚（放宽）

  std::string summary() const
  {
    std::ostringstream oss;
    oss << " MoveIt:\n";
    oss << "   - continuity_weight               : " << continuity_weight << "\n";
    oss << "   - condition_weight                : " << condition_weight << "\n";
    oss << "   - hard_condition_threshold        : " << hard_condition_threshold << "\n";
    oss << "   - hard_penalty                    : " << hard_penalty << "\n";
    return oss.str();
  }
};

class CostFunc {
public:
  CostFunc(ik_solver::IKSolver *ik_solver, const CostOptions &options = {});

  double compute(const std::vector<double> &q_from,
                 const std::vector<double> &q_to) const;

private:
  ik_solver::IKSolver *ik_solver_;
  CostOptions options_;
};

} // namespace calculator

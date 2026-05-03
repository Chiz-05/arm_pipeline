#pragma once

#include <map>
#include <string>
#include <vector>

#include "types/types.hpp"

namespace time_param_set {

struct ToppraLimits {
  std::vector<std::string> joint_names;
  std::map<std::string, double> max_vel;
  std::map<std::string, double> max_acc;
  int gridpoint_count{0};
  bool use_spline_parametrizer{false};

  void validate() const;
  std::string summary() const;
};

class ToppraTimeParameterizer {
public:
  explicit ToppraTimeParameterizer(const ToppraLimits &limits);

  bool compute(const types::Trajectory &geometric_traj, types::Trajectory &timed_traj,
               std::string &err) const;

private:
  ToppraLimits limits_;
};

} // namespace time_param_set

#pragma once

#include <map>
#include <string>
#include <vector>

#include "types/types.hpp"

namespace planner {

struct JointsPlannerConfig {
    double sample_dt{0.005};
    std::map<std::string, double> max_vel;
    std::map<std::string, double> max_acc;
    std::vector<double> lower_limits;
    std::vector<double> upper_limits;
};



struct QuinticCoefficients {
    double a0{0.0};
    double a1{0.0};
    double a2{0.0};
    double a3{0.0};
    double a4{0.0};
    double a5{0.0};
};

class JointsPlanner {
public:
    explicit JointsPlanner(const JointsPlannerConfig& config);

    bool plan(
        const types::GeometryPath& geo_path, types::Trajectory& traj, std::string& err) const;

private:
    JointsPlannerConfig config_;
};

} // namespace planner

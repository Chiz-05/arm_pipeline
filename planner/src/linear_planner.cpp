#include "planner/linear_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <utility>

#include <Eigen/SVD>

namespace planner {

LinearPlanner::LinearPlanner(const LinearPlannerConfig& config, ik_solver::IKSolver& ik_solver)
    : config_(config)
    , ik_solver_(ik_solver) {}

bool LinearPlanner::plan(
    const LinearRequest& req, types::Trajectory& traj, std::string& err) const {

    // 获得可运算的单位四元数
    const auto pose_quaternion = [](const types::Pose& pose) {
        return Eigen::Quaterniond(pose.qw, pose.qx, pose.qy, pose.qz).normalized();
    };

    // 正解得到初始位姿
    const std::vector<double>& start_positions = req.start_joints.positions;
    types::Pose start_pose;
    if (!ik_solver_.ComputeFK(start_positions, start_pose)) {
        err = "LinearPlanner: ComputeFK failed";
        return false;
    }

    // 采集路点（已包含绕轴采样）
    Eigen::Vector3d direction_base = req.direction;
    if (!req.direction_in_base_link) {
        direction_base = start_orientation * direction_base;
    }
    direction_base.normalize();
    const Eigen::Vector3d sample_axis    = selectSampleAxis(direction_base);
    const Eigen::Vector3d start_position{start_pose.x, start_pose.y, start_pose.z};
    const Eigen::Quaterniond start_orientation = pose_quaternion(start_pose);
    const int waypoint_count =
        std::max(1, static_cast<int>(std::ceil(req.length / config_.step_length)));

    JointSolutionAllLayers all_layer_solutions;
    all_layer_solutions.reserve(static_cast<std::size_t>(waypoint_count));

    JointSolutionLayer previous_solutions;
    previous_solutions.push_back(start_positions);

    for (int i = 1; i <= waypoint_count; ++i) {
        const double distance =
            (i == waypoint_count) ? req.length : std::min(i * config_.step_length, req.length);
        JointSolutionLayer single_layer_solution;
        if (!generateSinglePointSolutions(
                start_position, start_orientation, direction_base, sample_axis, distance,
                previous_solutions, single_layer_solution, err)) {
            return false;
        }
        previous_solutions = single_layer_solution;
        all_layer_solutions.push_back(std::move(single_layer_solution));
    }

    std::vector<std::vector<double>> best_path;
    if (!selectBestPathDp(all_layer_solutions, start_positions, best_path, err)) {
        return false;
    }

    buildTrajectory(config_.joint_names, start_positions, std::move(best_path), traj);
    return true;
}

Eigen::Vector3d LinearPlanner::selectSampleAxis(const Eigen::Vector3d& direction_base) const {
    const Eigen::Vector3d axis_z_base = Eigen::Vector3d::UnitZ();
    return std::abs(direction_base.dot(axis_z_base)) >= config_.alignment_threshold
             ? Eigen::Vector3d::UnitY()
             : Eigen::Vector3d::UnitZ();
}

types::Pose LinearPlanner::generateWaypoint(
    const Eigen::Vector3d& start_position, const Eigen::Quaterniond& start_orientation,
    const Eigen::Vector3d& direction_base, const Eigen::Vector3d& sample_axis, double distance,
    double rotation_offset) const {
    const Eigen::Vector3d target_position = start_position + direction_base * distance;
    const Eigen::Quaterniond target_orientation =
        start_orientation * Eigen::AngleAxisd(rotation_offset, sample_axis);

    types::Pose pose;
    pose.x  = target_position.x();
    pose.y  = target_position.y();
    pose.z  = target_position.z();
    pose.qx = target_orientation.x();
    pose.qy = target_orientation.y();
    pose.qz = target_orientation.z();
    pose.qw = target_orientation.w();
    return pose;
}

bool LinearPlanner::generateSinglePointSolutions(
    const Eigen::Vector3d& start_position, const Eigen::Quaterniond& start_orientation,
    const Eigen::Vector3d& direction_base, const Eigen::Vector3d& sample_axis, double distance,
    const JointSolutionLayer& previous_solutions, JointSolutionLayer& single_layer_solution,
    std::string& err) const {

    // 去重
    const auto quantize_joint_vector = [](const std::vector<double>& values) {
        constexpr double kEps = 1e-4;
        std::string key;
        key.reserve(values.size() * 8);
        for (double value : values) {
            const long rounded = static_cast<long>(std::round(value / kEps));
            key += std::to_string(rounded);
            key.push_back(',');
        }
        return key;
    };

    // 计算欧几里得距离判断关节空间连续性
    const auto joint_distance_l2 = [](const std::vector<double>& lhs,
                                      const std::vector<double>& rhs) {
        double sum = 0.0;
        for (std::size_t i = 0; i < lhs.size(); ++i) {
            const double delta = lhs[i] - rhs[i];
            sum += delta * delta;
        }
        return std::sqrt(sum);
    };

    // 两个解之间的单关节角度变化最大值
    const auto max_joint_delta = [](const std::vector<double>& lhs,
                                    const std::vector<double>& rhs) {
        double max_delta = 0.0;
        for (std::size_t i = 0; i < lhs.size(); ++i) {
            max_delta = std::max(max_delta, std::abs(lhs[i] - rhs[i]));
        }
        return max_delta;
    };

    // 计算绕轴偏移量
    std::vector<double> rotation_offsets;
    const double rotation_limit = std::abs(config_.max_sample_rotation);
    if (rotation_limit <= 1e-9 || config_.num_sample_rotation == 1) {
        rotation_offsets.push_back(0.0);
    } else {
        rotation_offsets.reserve(static_cast<std::size_t>(config_.num_sample_rotation));
        const double step =
            (2.0 * rotation_limit) / static_cast<double>(config_.num_sample_rotation - 1);
        for (int index = 0; index < config_.num_sample_rotation; ++index) {
            rotation_offsets.push_back(-rotation_limit + static_cast<double>(index) * step);
        }
    }

    // 依据上一点解集解下一点
    std::unordered_set<std::string> seen_keys;
    for (const auto& previous : previous_solutions) {
        for (double rotation_offset : rotation_offsets) {
            const types::Pose target_pose = generateWaypoint(
                start_position, start_orientation, direction_base, sample_axis, distance,
                rotation_offset);
            JointSolutionLayer candidate_solutions;
            if (!ik_solver_.ComputeSortedIKSolutions(
                    target_pose, previous, config_.lower_limits, config_.upper_limits,
                    candidate_solutions)) {
                continue;
            }
            for (auto& solution : candidate_solutions) {
                const std::string key = quantize_joint_vector(solution);
                if (seen_keys.insert(key).second) {
                    single_layer_solution.push_back(std::move(solution));
                }
            }
        }
    }

    if (single_layer_solution.empty()) {
        err = "LinearPlanner: IK failed at distance " + std::to_string(distance);
        return false;
    }

    // 根据前一点对单点候选解评分，在连续性接近时，选择单关节最大变化量最小的解
    struct ScoredSolution {
        double continuity{std::numeric_limits<double>::infinity()};
        double max_delta{std::numeric_limits<double>::infinity()};
        std::vector<double> positions;
    };

    std::vector<ScoredSolution> scored;
    scored.reserve(single_layer_solution.size());
    constexpr double kScoreEps = 1e-12;
    for (auto& solution : single_layer_solution) {
        double best_continuity = std::numeric_limits<double>::infinity();
        double best_max_delta  = std::numeric_limits<double>::infinity();
        for (const auto& previous : previous_solutions) {
            const double continuity = joint_distance_l2(solution, previous);
            const double delta      = max_joint_delta(solution, previous);
            if (continuity + kScoreEps < best_continuity) {
                best_continuity = continuity;
                best_max_delta  = delta;
            } else if (
                std::abs(continuity - best_continuity) <= kScoreEps && delta < best_max_delta) {
                best_max_delta = delta;
            }
        }
        scored.push_back({best_continuity, best_max_delta, std::move(solution)});
    }

    std::stable_sort(scored.begin(), scored.end(), [](const auto& lhs, const auto& rhs) {
        constexpr double kLocalScoreEps = 1e-12;
        if (std::abs(lhs.continuity - rhs.continuity) > kLocalScoreEps) {
            return lhs.continuity < rhs.continuity;
        }
        return lhs.max_delta < rhs.max_delta;
    });

    constexpr int kCapSolutionsPerWaypoint = 6;
    single_layer_solution.clear();
    const std::size_t keep =
        std::min(scored.size(), static_cast<std::size_t>(kCapSolutionsPerWaypoint));
    single_layer_solution.reserve(keep);
    for (std::size_t index = 0; index < keep; ++index) {
        single_layer_solution.push_back(std::move(scored[index].positions));
    }
    return true;
}

bool LinearPlanner::selectBestPathDp(
    const JointSolutionAllLayers& all_layer_solutions, const std::vector<double>& start_positions,
    std::vector<std::vector<double>>& best_path, std::string& err) const {

    // 单关节角度最大变化量
    const auto max_joint_delta = [](const std::vector<double>& lhs,
                                    const std::vector<double>& rhs) {
        double max_delta = 0.0;
        for (std::size_t i = 0; i < lhs.size(); ++i) {
            max_delta = std::max(max_delta, std::abs(lhs[i] - rhs[i]));
        }
        return max_delta;
    };

    const std::size_t waypoint_count = all_layer_solutions.size();
    // 路点*关节解 最小总代价
    std::vector<std::vector<double>> dp_costs(waypoint_count);
    // 当前解对应的上层最优解的下标
    std::vector<std::vector<int>> previous_indices(waypoint_count);

    dp_costs[0].assign(all_layer_solutions[0].size(), std::numeric_limits<double>::infinity());
    previous_indices[0].assign(all_layer_solutions[0].size(), -1);

    // 遍历第一个路点的所有解并计算代价
    for (std::size_t solution_index = 0; solution_index < all_layer_solutions[0].size();
         ++solution_index) {
        dp_costs[0][solution_index] =
            computeCost(start_positions, all_layer_solutions[0][solution_index]);
    }

    // 遍历所有点，计算当前点每个解与前一点每个解的总代价并进行累加
    for (std::size_t i = 1; i < waypoint_count; ++i) {
        const auto& previous_layer = all_layer_solutions[i - 1];
        const auto& current_layer  = all_layer_solutions[i];
        dp_costs[i].assign(current_layer.size(), std::numeric_limits<double>::infinity());
        previous_indices[i].assign(current_layer.size(), -1);

        // 遍历当前点所有解
        for (std::size_t current_index = 0; current_index < current_layer.size(); ++current_index) {
            for (std::size_t previous_index = 0; previous_index < previous_layer.size();
                 ++previous_index) {
                if (!std::isfinite(dp_costs[i - 1][previous_index])) {
                    continue;
                }

                const double delta =
                    max_joint_delta(previous_layer[previous_index], current_layer[current_index]);
                if (delta > config_.max_joint_jump_rad) {
                    continue;
                }

                const double total =
                    dp_costs[i - 1][previous_index]
                    + computeCost(previous_layer[previous_index], current_layer[current_index]);
                //总代价更小则替换，最终会找到当前层的一个解与前一层的一个解，他们之间有最小代价
                if (total < dp_costs[i][current_index]) {
                    dp_costs[i][current_index]         = total;
                    previous_indices[i][current_index] = static_cast<int>(previous_index);
                }
            }
        }

        // 判断是否每两个点之间的代价是有限值，若均为无限代价，则DP失败
        const bool any_connected =
            std::any_of(dp_costs[i].begin(), dp_costs[i].end(), [](double cost) {
                return std::isfinite(cost);
            });
        if (!any_connected) {
            err = "LinearPlanner: DP disconnected at sample " + std::to_string(i + 1);
            return false;
        }
    }

    // 最后一个点所有代价中的最小值，与上一点的解联系起来
    std::size_t best_last_index = 0;
    double best_last_cost       = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < dp_costs.back().size(); ++index) {
        if (dp_costs.back()[index] < best_last_cost) {
            best_last_cost  = dp_costs.back()[index];
            best_last_index = index;
        }
    }

    // 如果最后一点的所有解的累计代价均为无限值，则说明路径无解
    if (!std::isfinite(best_last_cost)) {
        err = "LinearPlanner: no connected IK path";
        return false;
    }

    // 由累计总代价最小的最后一点的解，向前推对应的上一个点，遍历，得到一条完整路径
    std::vector<std::vector<double>> best_path_reversed;
    best_path_reversed.reserve(waypoint_count);
    int current_index = static_cast<int>(best_last_index);
    for (int i = static_cast<int>(waypoint_count) - 1; i >= 0; --i) {
        best_path_reversed.push_back(
            all_layer_solutions[static_cast<std::size_t>(i)]
                               [static_cast<std::size_t>(current_index)]);

        // 将当前点对应的上一个点作为新的当前点进行下一次遍历
        current_index =
            previous_indices[static_cast<std::size_t>(i)][static_cast<std::size_t>(current_index)];
    }

    best_path.clear();
    best_path.reserve(waypoint_count);
    // 反向迭代器，将路径点按正序填入vector
    for (auto iter = best_path_reversed.rbegin(); iter != best_path_reversed.rend(); ++iter) {
        best_path.push_back(std::move(*iter));
    }
    return true;
}

void LinearPlanner::buildTrajectory(
    const std::vector<std::string>& joint_names, const std::vector<double>& start_positions,
    std::vector<std::vector<double>> best_path, types::Trajectory& traj) const {
    // 单关节角度变化最大值
    const auto max_joint_delta = [](const std::vector<double>& lhs,
                                    const std::vector<double>& rhs) {
        double max_delta = 0.0;
        for (std::size_t i = 0; i < lhs.size(); ++i) {
            max_delta = std::max(max_delta, std::abs(lhs[i] - rhs[i]));
        }
        return max_delta;
    };
    traj.joint_names = joint_names;
    traj.points.clear();
    traj.points.reserve(best_path.size() + 2);

    types::TrajectoryPoint start_point;
    start_point.positions = start_positions;
    traj.points.push_back(std::move(start_point));

    // 在起点和第一个点之间进行关节空间插值，避免两个点之间关节角跳变
    const double max_delta_to_first = max_joint_delta(start_positions, best_path.front());
    const int start_segments =
        std::max(1, static_cast<int>(std::ceil(max_delta_to_first / config_.max_joint_jump_rad)));
    for (int segment = 1; segment < start_segments; ++segment) {
        const double ratio = static_cast<double>(segment) / static_cast<double>(start_segments);
        std::vector<double> positions(start_positions.size(), 0.0);
        for (std::size_t index = 0; index < positions.size(); ++index) {
            positions[index] = start_positions[index]
                             + (best_path.front()[index] - start_positions[index]) * ratio;
        }
        types::TrajectoryPoint midpoint;
        midpoint.positions = std::move(positions);
        traj.points.push_back(std::move(midpoint));
    }

    for (auto& positions : best_path) {
        types::TrajectoryPoint waypoint;
        waypoint.positions = std::move(positions);
        traj.points.push_back(std::move(waypoint));
    }
}

double LinearPlanner::jacobianCondition(const std::vector<double>& q) const {
    constexpr double kLargeCost = 1e9;
    std::vector<std::vector<double>> jacobian;
    if (!ik_solver_.ComputeJacobian(q, jacobian)) {
        return kLargeCost;
    }

    Eigen::MatrixXd J(6, static_cast<Eigen::Index>(q.size()));
    for (std::size_t row = 0; row < jacobian.size(); ++row) {
        for (std::size_t col = 0; col < jacobian[row].size(); ++col) {
            J(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) = jacobian[row][col];
        }
    }

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J);
    const auto singular_values = svd.singularValues();

    const double smin = singular_values.minCoeff();
    const double smax = singular_values.maxCoeff();
    if (smin < 1e-8) {
        return kLargeCost;
    }
    return smax / smin;
}

double LinearPlanner::computeCost(
    const std::vector<double>& from, const std::vector<double>& to) const {
    const auto joint_distance_l2 = [](const std::vector<double>& lhs,
                                      const std::vector<double>& rhs) {
        double sum = 0.0;
        for (std::size_t i = 0; i < lhs.size(); ++i) {
            const double delta = lhs[i] - rhs[i];
            sum += delta * delta;
        }
        return std::sqrt(sum);
    };
    constexpr double kContinuityWeight       = 0.7;
    constexpr double kConditionWeight        = 0.4;
    constexpr double kHardConditionThreshold = 2000.0;
    constexpr double kHardPenalty            = 1e2;

    const double continuity_cost = joint_distance_l2(from, to);
    const double cond            = jacobianCondition(to);
    const double cond_penalty =
        (cond > kHardConditionThreshold) ? kHardPenalty : (cond * kConditionWeight);
    return kContinuityWeight * continuity_cost + cond_penalty;
}

} // namespace planner

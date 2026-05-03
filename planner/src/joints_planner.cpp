#include "planner/joints_planner.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace planner {

JointsPlanner::JointsPlanner(const JointsPlannerConfig& config)
    : config_(config) {}

bool JointsPlanner::plan(
    const types::GeometryPath& geo_path, types::Trajectory& traj, std::string& err) const {

    constexpr double kNormalizedVelocityPeak     = 1.875;
    constexpr double kNormalizedAccelerationPeak = 5.773502691896258;
    constexpr double kDurationScale              = 1.2;
    constexpr int kMaxDurationRefineIterations   = 3;

    const auto get_positive_limit = [&](const std::map<std::string, double>& limits,
                                        const std::string& joint_name, double default_value,
                                        const std::string& limit_name, double& value) -> bool {
        const auto it = limits.find(joint_name);

        if (it == limits.end()) {
            value = default_value;
        } else {
            value = std::abs(it->second);
        }

        if (value <= 0.0) {
            err = limit_name + " must be positive for joint: " + joint_name;
            return false;
        }

        return true;
    };

    const auto get_velocity_limit = [&](std::size_t joint_index, double& value) -> bool {
        return get_positive_limit(
            config_.max_vel, config_.joint_names[joint_index], 1.0, "velocity limit", value);
    };

    const auto get_acceleration_limit = [&](std::size_t joint_index, double& value) -> bool {
        return get_positive_limit(
            config_.max_acc, config_.joint_names[joint_index], 1.0, "acceleration limit", value);
    };

    // 估算该段路径初末速度、加速度均为0时的总时间
    const auto compute_initial_duration = [&](const std::vector<double>& start_positions,
                                              const std::vector<double>& target_positions,
                                              double& duration) -> bool {
        duration = config_.sample_dt;

        for (std::size_t joint_index = 0; joint_index < config_.joint_names.size(); ++joint_index) {
            const double delta =
                std::abs(target_positions[joint_index] - start_positions[joint_index]);

            double velocity_limit     = 0.0;
            double acceleration_limit = 0.0;

            if (!get_velocity_limit(joint_index, velocity_limit)) {
                return false;
            }

            if (!get_acceleration_limit(joint_index, acceleration_limit)) {
                return false;
            }

            // 根据速度和加速度约束找到路径执行的最小时间
            duration = std::max(duration, kNormalizedVelocityPeak * delta / velocity_limit);
            duration = std::max(
                duration, std::sqrt(kNormalizedAccelerationPeak * delta / acceleration_limit));
        }

        return true;
    };

    // 根据初末位置、速度、加速度、末点时间确定的五次多项式
    const auto compute_coefficients = [](double q0, double v0, double acc0, double q1, double v1,
                                         double acc1, double duration) {
        const double t1 = duration;
        const double t2 = duration * duration;
        const double t3 = t2 * duration;
        const double t4 = t3 * duration;
        const double t5 = t4 * duration;

        QuinticCoefficients coeff;
        coeff.a0 = q0;
        coeff.a1 = v0;
        coeff.a2 = 0.5 * acc0;

        coeff.a3 = (20.0 * (q1 - q0) - (8.0 * v1 + 12.0 * v0) * t1 - (3.0 * acc0 - acc1) * t2)
                 / (2.0 * t3);

        coeff.a4 =
            (30.0 * (q0 - q1) + (14.0 * v1 + 16.0 * v0) * t1 + (3.0 * acc0 - 2.0 * acc1) * t2)
            / (2.0 * t4);

        coeff.a5 =
            (12.0 * (q1 - q0) - (6.0 * v1 + 6.0 * v0) * t1 - (acc0 - acc1) * t2) / (2.0 * t5);

        return coeff;
    };

    // 使用计算后的系数，代入时间，计算插值点
    const auto evaluate_quintic = [](const QuinticCoefficients& coeff, double t, double& q,
                                     double& v, double& acc) {
        const double t2 = t * t;
        const double t3 = t2 * t;
        const double t4 = t3 * t;
        const double t5 = t4 * t;

        q = coeff.a0 + coeff.a1 * t + coeff.a2 * t2 + coeff.a3 * t3 + coeff.a4 * t4 + coeff.a5 * t5;

        v = coeff.a1 + 2.0 * coeff.a2 * t + 3.0 * coeff.a3 * t2 + 4.0 * coeff.a4 * t3
          + 5.0 * coeff.a5 * t4;

        acc = 2.0 * coeff.a2 + 6.0 * coeff.a3 * t + 12.0 * coeff.a4 * t2 + 20.0 * coeff.a5 * t3;
    };
    // 根据相邻两点位置，速度，加速度确认该段多项式系数
    const auto build_segment_coefficients = [&](const std::vector<std::vector<double>>& positions,
                                                const std::vector<types::JointArray>& velocities,
                                                const std::vector<types::JointArray>& accelerations,
                                                std::size_t segment, double duration) {
        std::vector<QuinticCoefficients> coefficients(config_.joint_names.size());

        for (std::size_t joint_index = 0; joint_index < config_.joint_names.size(); ++joint_index) {
            coefficients[joint_index] = compute_coefficients(
                positions[segment][joint_index], velocities[segment][joint_index],
                accelerations[segment][joint_index], positions[segment + 1][joint_index],
                velocities[segment + 1][joint_index], accelerations[segment + 1][joint_index],
                duration);
        }

        return coefficients;
    };

    // 根据每段系数和总时间 插值，通过传入引用改写
    const auto segment_satisfies_velocity_and_acceleration_limits =
        [&](const std::vector<QuinticCoefficients>& coefficients, double duration) -> bool {
        const int check_count =
            std::max(10, static_cast<int>(std::ceil(duration / config_.sample_dt)));

        for (int step = 0; step <= check_count; ++step) {
            const double t =
                duration * static_cast<double>(step) / static_cast<double>(check_count);

            for (std::size_t joint_index = 0; joint_index < config_.joint_names.size();
                 ++joint_index) {
                double q   = 0.0;
                double v   = 0.0;
                double acc = 0.0;

                evaluate_quintic(coefficients[joint_index], t, q, v, acc);

                double velocity_limit     = 0.0;
                double acceleration_limit = 0.0;

                if (!get_velocity_limit(joint_index, velocity_limit)) {
                    return false;
                }

                if (!get_acceleration_limit(joint_index, acceleration_limit)) {
                    return false;
                }

                if (std::abs(v) > velocity_limit + 1e-9) {
                    return false;
                }

                if (std::abs(acc) > acceleration_limit + 1e-9) {
                    return false;
                }
            }
        }

        return true;
    };

    // 检查该段路径总时间是否合理，如果超限，重新设置参数
    const auto resolve_segment_duration =
        [&](const std::vector<std::vector<double>>& positions,
            const std::vector<types::JointArray>& velocities,
            const std::vector<types::JointArray>& accelerations, std::size_t segment,
            double initial_duration, double& duration,
            std::vector<QuinticCoefficients>& coefficients) -> bool {
        duration = std::max(initial_duration, config_.sample_dt);

        for (int iter = 0; iter < kMaxDurationRefineIterations; ++iter) {
            coefficients =
                build_segment_coefficients(positions, velocities, accelerations, segment, duration);

            if (segment_satisfies_velocity_and_acceleration_limits(coefficients, duration)) {
                return true;
            }

            duration *= kDurationScale;
        }

        coefficients =
            build_segment_coefficients(positions, velocities, accelerations, segment, duration);

        return segment_satisfies_velocity_and_acceleration_limits(coefficients, duration);
    };

    (void)err;

    std::vector<std::vector<double>> positions;
    positions.reserve(geo_path.points.size());

    for (const auto& waypoint : geo_path.points) {
        positions.push_back(waypoint.positions);
    }

    std::vector<double> initial_segment_durations;
    initial_segment_durations.reserve(positions.size() - 1);

    for (std::size_t segment = 0; segment + 1 < positions.size(); ++segment) {
        double duration = 0.0;

        if (!compute_initial_duration(positions[segment], positions[segment + 1], duration)) {
            return false;
        }

        initial_segment_durations.push_back(duration);
    }

    std::vector<types::JointArray> velocities(positions.size());
    std::vector<types::JointArray> accelerations(positions.size());

    for (auto& velocity : velocities) {
        velocity.fill(0.0);
    }

    for (auto& acceleration : accelerations) {
        acceleration.fill(0.0);
    }

    for (std::size_t point_index = 1; point_index + 1 < positions.size(); ++point_index) {
        const double prev_duration  = initial_segment_durations[point_index - 1];
        const double next_duration  = initial_segment_durations[point_index];
        const double total_duration = prev_duration + next_duration;

        for (std::size_t joint_index = 0; joint_index < config_.joint_names.size(); ++joint_index) {
            const double prev_delta =
                positions[point_index][joint_index] - positions[point_index - 1][joint_index];

            const double next_delta =
                positions[point_index + 1][joint_index] - positions[point_index][joint_index];

            double waypoint_velocity = 0.0;

            if (prev_delta * next_delta > 0.0) {
                waypoint_velocity = (positions[point_index + 1][joint_index]
                                     - positions[point_index - 1][joint_index])
                                  / total_duration;
            }

            double velocity_limit = 0.0;
            if (!get_velocity_limit(joint_index, velocity_limit)) {
                return false;
            }

            waypoint_velocity = std::clamp(waypoint_velocity, -velocity_limit, velocity_limit);

            velocities[point_index][joint_index] = waypoint_velocity;
        }
    }

    traj.joint_names = config_.joint_names;
    traj.points.clear();

    double accumulated_time = 0.0;

    for (std::size_t segment = 0; segment + 1 < positions.size(); ++segment) {
        double duration = 0.0;
        std::vector<QuinticCoefficients> coefficients;

        if (!resolve_segment_duration(
                positions, velocities, accelerations, segment, initial_segment_durations[segment],
                duration, coefficients)) {
            err = "failed to satisfy velocity or acceleration limits";
            return false;
        }

        const int point_count =
            std::max(1, static_cast<int>(std::ceil(duration / config_.sample_dt)));
        // 从第二段开始，跳过每段第一个点，避免和上一段最后一个点重复
        for (int step = 0; step <= point_count; ++step) {
            if (segment > 0 && step == 0) {
                continue;
            }

            const bool is_last_point = step == point_count;

            const double t =
                is_last_point ? duration : std::min(duration, step * config_.sample_dt);

            types::TrajectoryPoint point;
            point.time_from_start = accumulated_time + t;
            point.positions.resize(config_.joint_names.size());

            for (std::size_t joint_index = 0; joint_index < config_.joint_names.size();
                 ++joint_index) {
                evaluate_quintic(
                    coefficients[joint_index], t, point.positions[joint_index],
                    point.velocities[joint_index], point.accelerations[joint_index]);

                if (is_last_point) {
                    point.positions[joint_index]     = positions[segment + 1][joint_index];
                    point.velocities[joint_index]    = velocities[segment + 1][joint_index];
                    point.accelerations[joint_index] = accelerations[segment + 1][joint_index];
                }

                if (!config_.lower_limits.empty()
                    && point.positions[joint_index] < config_.lower_limits[joint_index]) {
                    err = "joint below lower limit";
                    return false;
                }

                if (!config_.upper_limits.empty()
                    && point.positions[joint_index] > config_.upper_limits[joint_index]) {
                    err = "joint above upper limit";
                    return false;
                }

                double velocity_limit     = 0.0;
                double acceleration_limit = 0.0;

                if (!get_velocity_limit(joint_index, velocity_limit)) {
                    return false;
                }

                if (!get_acceleration_limit(joint_index, acceleration_limit)) {
                    return false;
                }

                if (std::abs(point.velocities[joint_index]) > velocity_limit + 1e-9) {
                    err = "joint velocity exceeds limit";
                    return false;
                }

                if (std::abs(point.accelerations[joint_index]) > acceleration_limit + 1e-9) {
                    err = "joint acceleration exceeds limit";
                    return false;
                }
            }

            traj.points.push_back(std::move(point));
        }

        // 计算走完当前段路径后的总时间，为下一段路径插值点生成时间戳提供基准
        accumulated_time += duration;
    }

    return true;
}
} // namespace planner

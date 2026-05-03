#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace types {

constexpr std::size_t kJointDoF = 6;
using JointArray = std::array<double, kJointDoF>;

// 三维坐标
struct Point3{
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

// 位姿
struct Pose {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double qx{0.0};
    double qy{0.0};
    double qz{0.0};
    double qw{1.0};
};

// 扭量 (线速度+角速度)
struct Twist {
    double vx{0.0};
    double vy{0.0};
    double vz{0.0};
    double wx{0.0};
    double wy{0.0};
    double wz{0.0};
};

// 关节状态
struct JointState {
    std::vector<std::string> names;
    std::vector<double> positions;
    JointArray velocities{};
    JointArray accelerations{};
};

// 路径
struct Path {
    std::vector<JointState> points;
};

// 轨迹点
struct TrajectoryPoint {
    std::vector<double> positions;
    JointArray velocities{};
    JointArray accelerations{};
    double time_from_start{0.0};
};

// 轨迹
struct Trajectory {
    std::vector<std::string> joint_names;
    std::vector<TrajectoryPoint> points;
};

struct GeometryPoint{
    std::vector<double> positions;
};

struct GeometryPath{
    int num_point{2};
    std::vector<GeometryPoint> points;
};

struct SolveResponse {
    Trajectory trajectory;
};

} // namespace types

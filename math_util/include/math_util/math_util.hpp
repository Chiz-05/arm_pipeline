#pragma once

#include "types/types.hpp"
#include <Eigen/Geometry>
#include <cmath>
#include <string>
#include <vector>

namespace math_util {
// 辅助函数：将 double vector 转为哈希 key 用于去重
// quantize 量化
// epsilon 量化精度
/*
v = {0.123456, 1.234567, -0.00009}
eps = 1e-4
k = "1235,12346,-1,"
*/
inline std::string quantizeVecToString(const std::vector<double>& v, double eps = 1e-4) {
    std::string k;
    k.reserve(v.size() * 8);
    for (double x : v) {
        long r = static_cast<long>(std::round(x / eps)); // 四舍五入 量化去重
        k += std::to_string(r);
        k.push_back(',');
    }
    return k;
}

// 辅助函数：计算关节 L2 距离
// 计算两个关节间的欧式距离
inline double distance_l2(const std::vector<double>& q, const std::vector<double>& q_ref) {
    const size_t n = std::min(q.size(), q_ref.size());  // 取两向量中最小长度
    double sum = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double d = q[i] - q_ref[i];
        sum += d * d;
    }
    return std::sqrt(sum);
}

// 辅助函数：单关节最大变化量
inline double max_joint_delta(const std::vector<double>& q, const std::vector<double>& q_ref) {
    const size_t n   = std::min(q.size(), q_ref.size());
    double max_delta = 0.0;
    for (size_t i = 0; i < n; ++i) {
        max_delta = std::max(max_delta, std::abs(q[i] - q_ref[i]));
    }
    return max_delta;
}

// 辅助函数：四元数转旋转矩阵
inline Eigen::Isometry3d poseToIsometry(const types::Pose& pose) {
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    iso.translation() << pose.x, pose.y, pose.z;
    const Eigen::Quaterniond quaternion(pose.qw, pose.qx, pose.qy, pose.qz);
    iso.linear() = quaternion.normalized().toRotationMatrix();
    return iso;
}
} // namespace math_util

// 碰撞内部封装的 IK
// joint_positions -> link_poses
#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>

namespace collision
{

class RobotKinematics
{
public:
  virtual ~RobotKinematics() = default;

  virtual bool loadModel(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                         const std::vector<std::string>& link_names, std::string& err) = 0;
  virtual bool computeLinkPoses(const std::vector<double>& joint_positions,
                                std::unordered_map<std::string, Eigen::Isometry3d>& link_poses,
                                std::string& err) const = 0;
  virtual bool isLoaded() const noexcept = 0;
};

class UrdfRobotKinematics final : public RobotKinematics
{
public:
  UrdfRobotKinematics();
  ~UrdfRobotKinematics() override;

  UrdfRobotKinematics(const UrdfRobotKinematics&) = delete;
  UrdfRobotKinematics& operator=(const UrdfRobotKinematics&) = delete;
  UrdfRobotKinematics(UrdfRobotKinematics&&) noexcept;
  UrdfRobotKinematics& operator=(UrdfRobotKinematics&&) noexcept;

  bool loadModel(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                 const std::vector<std::string>& link_names, std::string& err) override;
  bool computeLinkPoses(const std::vector<double>& joint_positions,
                        std::unordered_map<std::string, Eigen::Isometry3d>& link_poses,
                        std::string& err) const override;
  bool isLoaded() const noexcept override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace collision

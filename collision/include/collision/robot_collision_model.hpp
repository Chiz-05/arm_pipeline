// 机器人碰撞静态数据
// 包括 URDF collision geometry 提取、link 名、object id、priority
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "collision/coal_scene.hpp"

namespace collision
{

class RobotCollisionModel
{
public:
  struct Entry
  {
    std::string id;
    std::string link_name;
    int check_priority{ 0 };
    Eigen::Isometry3d origin{ Eigen::Isometry3d::Identity() };
    CollisionGeometrySpec geometry;
  };

  bool loadFromUrdf(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                    const std::string& ee_link_name, std::string& err);

  bool isLoaded() const noexcept;
  std::uint64_t version() const noexcept;
  std::size_t jointCount() const noexcept;
  const std::vector<std::string>& jointNames() const noexcept;
  const std::vector<Entry>& entries() const noexcept;
  std::vector<std::string> linkNames() const;

private:
  bool loaded_{ false };
  std::uint64_t version_{ 0 };
  std::vector<std::string> joint_names_;
  std::vector<Entry> entries_;
};

}  // namespace collision

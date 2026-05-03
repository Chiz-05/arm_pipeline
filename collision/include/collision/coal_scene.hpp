#pragma once

// C++
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// Math & ROS
#include <Eigen/Geometry>
#include <rclcpp/time.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// Coal
#include <coal/collision.h>
#include <coal/collision_object.h>
#include <coal/shape/geometric_shapes.h>

namespace collision
{

// 碰撞物体分组
enum class CollisionObjectGroup
{
  Robot,
  World,
};

// 碰撞检测策略
/*
  1. FastReject: 根据优先级快速检查，一旦发现碰撞即停止检查并返回结果
  2. CollectAll: 检查所有可能的碰撞对，收集所有碰撞信息并返回结果
*/
enum class CollisionCheckPolicy
{
  FastReject,
  CollectAll,
};

// 碰撞物体形状
enum class CollisionGeometryType
{
  Box,
  Sphere,
  Capsule,  // 胶囊
  Cylinder,
  Mesh,
};

// 碰撞物体参数
struct CollisionGeometrySpec
{
  CollisionGeometryType type{ CollisionGeometryType::Box };
  Eigen::Vector3d size{ 1.0, 1.0, 1.0 };
  double radius{ 0.5 };
  double length{ 1.0 };
  std::string mesh_path;
  // 网格缩放，默认为1.0
  Eigen::Vector3d mesh_scale{ 1.0, 1.0, 1.0 };

  static CollisionGeometrySpec makeBox(double x, double y, double z);
  static CollisionGeometrySpec makeSphere(double radius);
  static CollisionGeometrySpec makeCapsule(double radius, double length);
  static CollisionGeometrySpec makeCylinder(double radius, double length);
  static CollisionGeometrySpec makeMesh(const std::string& mesh_path,
                                        const Eigen::Vector3d& mesh_scale = Eigen::Vector3d::Ones());
};

// 碰撞物体规格
struct CollisionObjectSpec
{
  std::string id;
  CollisionObjectGroup group{ CollisionObjectGroup::World };
  int check_priority{ 0 };
  CollisionGeometrySpec geometry;
  Eigen::Isometry3d pose{ Eigen::Isometry3d::Identity() };
  bool enabled{ true };
};

// 碰撞对信息
struct CollisionPair
{
  std::string first_id;
  std::string second_id;
  CollisionObjectGroup first_group{ CollisionObjectGroup::Robot };
  CollisionObjectGroup second_group{ CollisionObjectGroup::World };
  double penetration_depth{ 0.0 };  // 穿透深度
  Eigen::Vector3d position{ Eigen::Vector3d::Zero() }; // 碰撞点位置, 三维坐标
  Eigen::Vector3d normal{ Eigen::Vector3d::Zero() };  // 碰撞法线, 从first指向second的单位向量
};

// 碰撞检测结果
struct CollisionCheckResult
{
  bool collision_free{ true };
  std::vector<CollisionPair> pairs;
  std::string message;
};

// 碰撞场景选项
struct CollisionSceneOptions
{
  std::size_t max_contacts_per_pair{ 1 }; // 每对碰撞物体的最大接触点数量
  std::size_t max_pairs{ 16 };  // 最大碰撞对数量，超过后将停止检测并返回结果
  double security_margin{ 0.0 };  // 安全边距，碰撞检测时将物体扩展这个距离以增加安全性
};

// 碰撞场景类
class CollisionScene
{
public:
  explicit CollisionScene(CollisionSceneOptions options = {});

  // 碰撞物体管理
  bool upsertObject(CollisionObjectSpec spec, std::string& err);  // 插入或更新碰撞物体
  bool removeObject(const std::string& id);   // 移除碰撞物体
  void clear();   // 清空所有碰撞物体
  bool setPose(const std::string& id, const Eigen::Isometry3d& pose);   // 设置碰撞物体位姿
  bool setEnabled(const std::string& id, bool enabled);   // 启用或禁用碰撞物体
  bool contains(const std::string& id) const;  // 检查是否包含指定ID的碰撞物体
  std::vector<std::string> ids(CollisionObjectGroup group) const;   // 获取指定组别的所有碰撞物体ID

  // 碰撞检测 (外碰撞)
  bool checkRobotWorldCollision(CollisionCheckResult& result,
                                CollisionCheckPolicy policy = CollisionCheckPolicy::FastReject) const;

  // FOXGLOVE 可视化
  visualization_msgs::msg::MarkerArray makeFoxgloveMarkers(const std::string& frame_id, const rclcpp::Time& stamp,
                                                           const std::string& marker_ns = "coal_collision",
                                                           bool clear_previous = true) const;
private:
  // 碰撞物体条目，包含规格、几何体和碰撞对象
  struct ObjectEntry
  {
    CollisionObjectSpec spec;
    std::shared_ptr<coal::CollisionGeometry> geometry;
    std::unique_ptr<coal::CollisionObject> object;
  };

  // 内部方法 ??? 
  void rebuildGroupEntriesLocked();
  // 检查碰撞对，返回是否发生碰撞
  bool checkPairs(CollisionCheckResult& result, CollisionCheckPolicy policy) const;

  CollisionSceneOptions options_;
  mutable std::mutex mutex_;
  std::map<std::string, ObjectEntry> objects_;
  std::vector<ObjectEntry*> robot_entries_;
  std::vector<ObjectEntry*> world_entries_;
};

}  // namespace collision

#include "collision/coal_scene.hpp"

#include "collision/mesh_resource.hpp"

#include <algorithm>
#include <sstream>
#include <utility>

#include <geometry_msgs/msg/pose.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace collision
{
// 匿名命名空间
namespace
{
// 检查 pose 是否有效 (不是 NaN 或 Inf)
bool finitePose(const Eigen::Isometry3d& pose)
{
  return pose.matrix().allFinite();
}

// 将 Eigen 位姿转换为 coal::Transform3s
coal::Transform3s toCoalTransform(const Eigen::Isometry3d& pose)
{
  return coal::Transform3s(pose.linear().cast<coal::Scalar>(), pose.translation().cast<coal::Scalar>());
}

// 将 Eigen 位姿转为 ROS Pose 消息
geometry_msgs::msg::Pose toPoseMsg(const Eigen::Isometry3d& pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();

  Eigen::Quaterniond quat(pose.linear());
  quat.normalize();
  msg.orientation.x = quat.x();
  msg.orientation.y = quat.y();
  msg.orientation.z = quat.z();
  msg.orientation.w = quat.w();
  return msg;
}

// 物体组别对应颜色
std_msgs::msg::ColorRGBA groupColor(CollisionObjectGroup group, bool enabled)
{
  std_msgs::msg::ColorRGBA color;
  if (group == CollisionObjectGroup::Robot) // 绿色
  {
    color.r = 0.10F;
    color.g = 0.72F;
    color.b = 0.34F;
    color.a = enabled ? 0.45F : 0.12F;
  }
  else // 橙色
  {
    color.r = 0.95F;
    color.g = 0.48F;
    color.b = 0.12F;
    color.a = enabled ? 0.45F : 0.12F;
  }
  return color;
}

// 组别名称
const char* groupName(CollisionObjectGroup group)
{
  return group == CollisionObjectGroup::Robot ? "robot" : "world";
}

// 生成碰撞检测结果消息
/*
  示例:
  - collision free
  - collision detected: robot_link_1 <-> world_obstacle_1, robot_link_2 <-> world_obstacle_2
*/
std::string makeMessage(const CollisionCheckResult& result)
{
  if (result.collision_free)
  {
    return "collision free";
  }

  std::ostringstream oss;
  oss << "collision detected";
  for (std::size_t i = 0; i < result.pairs.size(); ++i)
  {
    oss << (i == 0 ? ": " : ", ") << result.pairs[i].first_id << " <-> " << result.pairs[i].second_id;
  }
  return oss.str();
}

// 根据碰撞物体规格填充 Foxglove Marker 的尺寸和类型
void fillMarkerScale(const CollisionGeometrySpec& geometry, visualization_msgs::msg::Marker& marker)
{
  switch (geometry.type)
  {
    case CollisionGeometryType::Box:
      marker.type = visualization_msgs::msg::Marker::CUBE;
      marker.scale.x = geometry.size.x();
      marker.scale.y = geometry.size.y();
      marker.scale.z = geometry.size.z();
      break;
    case CollisionGeometryType::Sphere:
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.scale.x = geometry.radius * 2.0;
      marker.scale.y = geometry.radius * 2.0;
      marker.scale.z = geometry.radius * 2.0;
      break;
    case CollisionGeometryType::Capsule:
      marker.type = visualization_msgs::msg::Marker::CYLINDER;
      marker.scale.x = geometry.radius * 2.0;
      marker.scale.y = geometry.radius * 2.0;
      marker.scale.z = geometry.length + geometry.radius * 2.0;
      break;
    case CollisionGeometryType::Cylinder:
      marker.type = visualization_msgs::msg::Marker::CYLINDER;
      marker.scale.x = geometry.radius * 2.0;
      marker.scale.y = geometry.radius * 2.0;
      marker.scale.z = geometry.length;
      break;
    case CollisionGeometryType::Mesh:
      marker.type = visualization_msgs::msg::Marker::MESH_RESOURCE;
      marker.mesh_resource = meshResourceUri(geometry.mesh_path);
      marker.scale.x = geometry.mesh_scale.x();
      marker.scale.y = geometry.mesh_scale.y();
      marker.scale.z = geometry.mesh_scale.z();
      break;
  }
}

}  // namespace

// 标准构造 Spec 对象
CollisionGeometrySpec CollisionGeometrySpec::makeBox(double x, double y, double z)
{
  CollisionGeometrySpec spec;
  spec.type = CollisionGeometryType::Box;
  spec.size = Eigen::Vector3d(x, y, z);
  return spec;
}

CollisionGeometrySpec CollisionGeometrySpec::makeSphere(double radius)
{
  CollisionGeometrySpec spec;
  spec.type = CollisionGeometryType::Sphere;
  spec.radius = radius;
  return spec;
}

CollisionGeometrySpec CollisionGeometrySpec::makeCapsule(double radius, double length)
{
  CollisionGeometrySpec spec;
  spec.type = CollisionGeometryType::Capsule;
  spec.radius = radius;
  spec.length = length;
  return spec;
}

CollisionGeometrySpec CollisionGeometrySpec::makeCylinder(double radius, double length)
{
  CollisionGeometrySpec spec;
  spec.type = CollisionGeometryType::Cylinder;
  spec.radius = radius;
  spec.length = length;
  return spec;
}

CollisionGeometrySpec CollisionGeometrySpec::makeMesh(const std::string& mesh_path,
                                                      const Eigen::Vector3d& mesh_scale)
{
  CollisionGeometrySpec spec;
  spec.type = CollisionGeometryType::Mesh;
  spec.mesh_path = mesh_path;
  spec.mesh_scale = mesh_scale;
  return spec;
}

// CollisionScene 构造函数
CollisionScene::CollisionScene(CollisionSceneOptions options) : options_(std::move(options))
{
  // max_contacts_per_pair 最小为 1
  options_.max_contacts_per_pair = std::max<std::size_t>(1, options_.max_contacts_per_pair);
}

bool CollisionScene::upsertObject(CollisionObjectSpec spec, std::string& err)
{
  err.clear();
  if (spec.id.empty())
  {
    err = "collision object id is empty";
    return false;
  }
  if (!finitePose(spec.pose))
  {
    err = "collision object pose must be finite";
    return false;
  }

  std::shared_ptr<coal::CollisionGeometry> geometry;
  if (!fetchCollisionGeometry(spec.geometry, geometry, err))
  {
    return false;
  }

  ObjectEntry entry;
  entry.spec = std::move(spec);
  entry.geometry = std::move(geometry);
  entry.object = std::make_unique<coal::CollisionObject>(entry.geometry, toCoalTransform(entry.spec.pose));

  const std::string id = entry.spec.id;
  std::scoped_lock<std::mutex> lock(mutex_);
  objects_[id] = std::move(entry);
  rebuildGroupEntriesLocked();
  return true;
}

bool CollisionScene::removeObject(const std::string& id)
{
  std::scoped_lock<std::mutex> lock(mutex_);
  const bool removed = objects_.erase(id) > 0;
  if (removed)
  {
    rebuildGroupEntriesLocked();
  }
  return removed;
}

void CollisionScene::clear()
{
  std::scoped_lock<std::mutex> lock(mutex_);
  objects_.clear();
  robot_entries_.clear();
  world_entries_.clear();
}

bool CollisionScene::setPose(const std::string& id, const Eigen::Isometry3d& pose)
{
  if (!finitePose(pose))
  {
    return false;
  }

  std::scoped_lock<std::mutex> lock(mutex_);
  auto it = objects_.find(id);
  if (it == objects_.end())
  {
    return false;
  }
  it->second.spec.pose = pose;
  it->second.object->setTransform(toCoalTransform(pose));
  it->second.object->computeAABB();
  return true;
}

bool CollisionScene::setEnabled(const std::string& id, bool enabled)
{
  std::scoped_lock<std::mutex> lock(mutex_);
  auto it = objects_.find(id);
  if (it == objects_.end())
  {
    return false;
  }
  it->second.spec.enabled = enabled;
  return true;
}

bool CollisionScene::contains(const std::string& id) const
{
  std::scoped_lock<std::mutex> lock(mutex_);
  return objects_.find(id) != objects_.end();
}

std::vector<std::string> CollisionScene::ids(CollisionObjectGroup group) const
{
  std::vector<std::string> out;
  std::scoped_lock<std::mutex> lock(mutex_);
  const auto& entries = group == CollisionObjectGroup::Robot ? robot_entries_ : world_entries_;
  out.reserve(entries.size());
  for (const auto* entry : entries)
  {
    out.push_back(entry->spec.id);
  }
  return out;
}

void CollisionScene::rebuildGroupEntriesLocked()
{
  robot_entries_.clear();
  world_entries_.clear();
  robot_entries_.reserve(objects_.size());
  world_entries_.reserve(objects_.size());

  for (auto& [_, entry] : objects_)
  {
    if (entry.spec.group == CollisionObjectGroup::Robot)
    {
      robot_entries_.push_back(&entry);
    }
    else
    {
      world_entries_.push_back(&entry);
    }
  }

  auto compare_entries = [](const ObjectEntry* lhs, const ObjectEntry* rhs) {
    if (lhs->spec.check_priority != rhs->spec.check_priority)
    {
      return lhs->spec.check_priority > rhs->spec.check_priority;
    }
    return lhs->spec.id < rhs->spec.id;
  };
  std::sort(robot_entries_.begin(), robot_entries_.end(), compare_entries);
  std::sort(world_entries_.begin(), world_entries_.end(), compare_entries);
}

bool CollisionScene::checkRobotWorldCollision(CollisionCheckResult& result, CollisionCheckPolicy policy) const
{
  return checkPairs(result, policy);
}

bool CollisionScene::checkPairs(CollisionCheckResult& result, CollisionCheckPolicy policy) const
{
  result = CollisionCheckResult{};

  coal::CollisionRequest request;
  request.num_max_contacts =
      policy == CollisionCheckPolicy::FastReject ? 1U : static_cast<unsigned int>(options_.max_contacts_per_pair);
  request.enable_contact = true;
  request.security_margin = static_cast<coal::Scalar>(options_.security_margin);

  std::scoped_lock<std::mutex> lock(mutex_);
  for (const auto* robot : robot_entries_)
  {
    if (!robot->spec.enabled)
    {
      continue;
    }
    for (const auto* world : world_entries_)
    {
      if (!world->spec.enabled)
      {
        continue;
      }

      coal::CollisionResult coal_result;
      coal::collide(robot->object.get(), world->object.get(), request, coal_result);
      if (!coal_result.isCollision())
      {
        continue;
      }

      const auto& contacts = coal_result.getContacts();
      if (contacts.empty())
      {
        continue;
      }

      if (policy == CollisionCheckPolicy::FastReject)
      {
        const auto& contact = contacts.front();
        CollisionPair pair;
        pair.first_id = robot->spec.id;
        pair.second_id = world->spec.id;
        pair.first_group = robot->spec.group;
        pair.second_group = world->spec.group;
        pair.penetration_depth = contact.penetration_depth;
        pair.position = contact.pos.cast<double>();
        pair.normal = contact.normal.cast<double>();
        result.pairs.push_back(std::move(pair));
        result.collision_free = false;
        result.message = makeMessage(result);
        return false;
      }

      for (const auto& contact : contacts)
      {
        CollisionPair pair;
        pair.first_id = robot->spec.id;
        pair.second_id = world->spec.id;
        pair.first_group = robot->spec.group;
        pair.second_group = world->spec.group;
        pair.penetration_depth = contact.penetration_depth;
        pair.position = contact.pos.cast<double>();
        pair.normal = contact.normal.cast<double>();
        result.pairs.push_back(std::move(pair));
      }

      if (options_.max_pairs > 0 && result.pairs.size() >= options_.max_pairs)
      {
        result.collision_free = false;
        result.message = makeMessage(result);
        return false;
      }
    }
  }

  result.collision_free = result.pairs.empty();
  result.message = makeMessage(result);
  return result.collision_free;
}

visualization_msgs::msg::MarkerArray CollisionScene::makeFoxgloveMarkers(const std::string& frame_id,
                                                                         const rclcpp::Time& stamp,
                                                                         const std::string& marker_ns,
                                                                         bool clear_previous) const
{
  visualization_msgs::msg::MarkerArray marker_array;
  int marker_id = 0;
  if (clear_previous)
  {
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = frame_id;
    clear_marker.header.stamp = stamp;
    clear_marker.ns = marker_ns;
    clear_marker.id = marker_id++;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(std::move(clear_marker));
  }

  std::scoped_lock<std::mutex> lock(mutex_);
  for (const auto& [id, entry] : objects_)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = marker_ns + "/" + groupName(entry.spec.group);
    marker.id = marker_id++;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = toPoseMsg(entry.spec.pose);
    marker.color = groupColor(entry.spec.group, entry.spec.enabled);
    marker.text = id;
    fillMarkerScale(entry.spec.geometry, marker);
    marker_array.markers.push_back(std::move(marker));
  }
  return marker_array;
}

}  // namespace collision

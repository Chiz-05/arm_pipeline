#include "collision/robot_collision_model.hpp"

#include "collision/mesh_resource.hpp"

#include <urdf/model.h>

#include <algorithm>
#include <unordered_map>
#include <utility>

namespace collision
{
namespace
{

Eigen::Isometry3d toEigenPose(const urdf::Pose& pose)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  const Eigen::Quaterniond quaternion(pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z);
  result.linear() = quaternion.normalized().toRotationMatrix();
  return result;
}

bool buildGeometrySpec(const urdf::GeometrySharedPtr& geometry, CollisionGeometrySpec& spec, std::string& err)
{
  if (!geometry)
  {
    err = "collision geometry is null";
    return false;
  }

  switch (geometry->type)
  {
    case urdf::Geometry::BOX:
    {
      const auto* box = dynamic_cast<const urdf::Box*>(geometry.get());
      if (!box)
      {
        err = "failed to cast URDF box geometry";
        return false;
      }
      spec = CollisionGeometrySpec::makeBox(box->dim.x, box->dim.y, box->dim.z);
      return true;
    }

    case urdf::Geometry::SPHERE:
    {
      const auto* sphere = dynamic_cast<const urdf::Sphere*>(geometry.get());
      if (!sphere)
      {
        err = "failed to cast URDF sphere geometry";
        return false;
      }
      spec = CollisionGeometrySpec::makeSphere(sphere->radius);
      return true;
    }

    case urdf::Geometry::CYLINDER:
    {
      const auto* cylinder = dynamic_cast<const urdf::Cylinder*>(geometry.get());
      if (!cylinder)
      {
        err = "failed to cast URDF cylinder geometry";
        return false;
      }
      spec = CollisionGeometrySpec::makeCylinder(cylinder->radius, cylinder->length);
      return true;
    }

    case urdf::Geometry::MESH:
    {
      const auto* mesh = dynamic_cast<const urdf::Mesh*>(geometry.get());
      if (!mesh)
      {
        err = "failed to cast URDF mesh geometry";
        return false;
      }

      std::string mesh_path;
      if (!resolveMeshPath(mesh->filename, mesh_path, err))
      {
        return false;
      }
      spec = CollisionGeometrySpec::makeMesh(mesh_path, Eigen::Vector3d(mesh->scale.x, mesh->scale.y, mesh->scale.z));
      return true;
    }

    default:
      err = "unsupported URDF collision geometry type";
      return false;
  }
}

std::vector<urdf::CollisionSharedPtr> collectCollisions(const urdf::LinkConstSharedPtr& link)
{
  std::vector<urdf::CollisionSharedPtr> collisions;
  if (!link)
  {
    return collisions;
  }

  if (!link->collision_array.empty())
  {
    collisions.reserve(link->collision_array.size());
    for (const auto& collision : link->collision_array)
    {
      if (collision)
      {
        collisions.push_back(collision);
      }
    }
    return collisions;
  }

  if (link->collision)
  {
    collisions.push_back(link->collision);
  }
  return collisions;
}

std::unordered_map<std::string, int> computeLinkDepths(const urdf::Model& urdf_model)
{
  std::unordered_map<std::string, int> depths;
  depths.reserve(urdf_model.links_.size());
  for (const auto& [link_name, link] : urdf_model.links_)
  {
    int depth = 0;
    for (auto current = link; current; current = current->getParent())
    {
      if (current->name == link_name)
      {
        continue;
      }
      ++depth;
    }
    depths.emplace(link_name, depth);
  }
  return depths;
}

bool computeMainChainDistances(const urdf::Model& urdf_model, const std::string& ee_link_name,
                               std::unordered_map<std::string, int>& distances, std::string& err)
{
  distances.clear();
  err.clear();
  if (ee_link_name.empty())
  {
    return true;
  }

  const urdf::LinkConstSharedPtr ee_link = urdf_model.getLink(ee_link_name);
  if (!ee_link)
  {
    err = "ee link not found in collision model: " + ee_link_name;
    return false;
  }

  int distance = 0;
  for (auto current = ee_link; current; current = current->getParent(), ++distance)
  {
    distances[current->name] = distance;
  }
  return true;
}

int computeCheckPriority(const std::string& link_name, const std::unordered_map<std::string, int>& link_depths,
                         const std::unordered_map<std::string, int>& main_chain_distances)
{
  constexpr int kMainChainPriorityBase = 1000000;

  const auto main_chain_it = main_chain_distances.find(link_name);
  if (main_chain_it != main_chain_distances.end())
  {
    return kMainChainPriorityBase - main_chain_it->second;
  }

  const auto depth_it = link_depths.find(link_name);
  if (depth_it != link_depths.end())
  {
    return depth_it->second;
  }

  return 0;
}

}  // namespace

bool RobotCollisionModel::loadFromUrdf(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                                       const std::string& ee_link_name, std::string& err)
{
  err.clear();
  if (urdf_xml.empty())
  {
    err = "urdf_xml is empty";
    return false;
  }
  if (joint_names.empty())
  {
    err = "joint_names is empty";
    return false;
  }

  urdf::Model urdf_model;
  if (!urdf_model.initString(urdf_xml))
  {
    err = "failed to parse urdf_xml for collision";
    return false;
  }

  const auto link_depths = computeLinkDepths(urdf_model);
  std::unordered_map<std::string, int> main_chain_distances;
  if (!computeMainChainDistances(urdf_model, ee_link_name, main_chain_distances, err))
  {
    return false;
  }

  std::vector<Entry> entries;
  for (const auto& [link_name, link] : urdf_model.links_)
  {
    const auto collisions = collectCollisions(link);
    if (collisions.empty())
    {
      continue;
    }

    for (std::size_t collision_index = 0; collision_index < collisions.size(); ++collision_index)
    {
      CollisionGeometrySpec geometry;
      if (!buildGeometrySpec(collisions[collision_index]->geometry, geometry, err))
      {
        err = "link '" + link_name + "': " + err;
        return false;
      }

      Entry entry;
      entry.link_name = link_name;
      entry.check_priority = computeCheckPriority(link_name, link_depths, main_chain_distances);
      entry.origin = toEigenPose(collisions[collision_index]->origin);
      entry.geometry = std::move(geometry);
      entry.id = "robot/" + link_name;
      if (collision_index > 0)
      {
        entry.id += "/" + std::to_string(collision_index);
      }
      entries.push_back(std::move(entry));
    }
  }

  std::sort(entries.begin(), entries.end(), [](const Entry& lhs, const Entry& rhs) {
    if (lhs.check_priority != rhs.check_priority)
    {
      return lhs.check_priority > rhs.check_priority;
    }
    return lhs.id < rhs.id;
  });

  if (entries.empty())
  {
    err = "no collision objects were extracted from urdf_xml";
    return false;
  }

  joint_names_ = joint_names;
  entries_ = std::move(entries);
  loaded_ = true;
  ++version_;
  err.clear();
  return true;
}

bool RobotCollisionModel::isLoaded() const noexcept
{
  return loaded_;
}

std::uint64_t RobotCollisionModel::version() const noexcept
{
  return version_;
}

std::size_t RobotCollisionModel::jointCount() const noexcept
{
  return joint_names_.size();
}

const std::vector<std::string>& RobotCollisionModel::jointNames() const noexcept
{
  return joint_names_;
}

const std::vector<RobotCollisionModel::Entry>& RobotCollisionModel::entries() const noexcept
{
  return entries_;
}

std::vector<std::string> RobotCollisionModel::linkNames() const
{
  std::vector<std::string> link_names;
  link_names.reserve(entries_.size());
  for (const auto& entry : entries_)
  {
    link_names.push_back(entry.link_name);
  }
  return link_names;
}

}  // namespace collision

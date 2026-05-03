#include "collision/robot_kinematics.hpp"

#include <urdf/model.h>

#include <Eigen/Geometry>

#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace collision
{
namespace
{

constexpr double kAxisNormEpsilon = 1e-12;

Eigen::Isometry3d toEigenPose(const urdf::Pose& pose)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  const Eigen::Quaterniond quaternion(pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z);
  result.linear() = quaternion.normalized().toRotationMatrix();
  return result;
}

Eigen::Vector3d toEigenVector(const urdf::Vector3& vector)
{
  return Eigen::Vector3d(vector.x, vector.y, vector.z);
}

Eigen::Isometry3d jointMotionTransform(int joint_type, const Eigen::Vector3d& axis, double joint_value)
{
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  const double axis_norm = axis.norm();
  if (axis_norm <= kAxisNormEpsilon)
  {
    return result;
  }

  const Eigen::Vector3d normalized_axis = axis / axis_norm;
  switch (joint_type)
  {
    case urdf::Joint::REVOLUTE:
    case urdf::Joint::CONTINUOUS:
      result.linear() = Eigen::AngleAxisd(joint_value, normalized_axis).toRotationMatrix();
      break;
    case urdf::Joint::PRISMATIC:
      result.translation() = normalized_axis * joint_value;
      break;
    default:
      break;
  }

  return result;
}

}  // namespace

struct UrdfRobotKinematics::Impl
{
  struct JointNode
  {
    std::string name;
    std::string parent_link;
    std::string child_link;
    int joint_type{ urdf::Joint::UNKNOWN };
    Eigen::Isometry3d parent_to_joint{ Eigen::Isometry3d::Identity() };
    Eigen::Vector3d axis{ Eigen::Vector3d::Zero() };
    int ordered_joint_index{ -1 };
    int mimic_source_joint_index{ -1 };
    double mimic_multiplier{ 1.0 };
    double mimic_offset{ 0.0 };
  };

  bool loaded{ false };
  std::string root_link_name;
  std::size_t expected_joint_count{ 0 };
  std::vector<JointNode> joints;
  std::unordered_map<std::string, std::vector<std::size_t>> child_joint_indices_by_parent_link;
  std::vector<std::string> required_link_names;
};

UrdfRobotKinematics::UrdfRobotKinematics() : impl_(std::make_unique<Impl>())
{
}

UrdfRobotKinematics::~UrdfRobotKinematics() = default;

UrdfRobotKinematics::UrdfRobotKinematics(UrdfRobotKinematics&&) noexcept = default;

UrdfRobotKinematics& UrdfRobotKinematics::operator=(UrdfRobotKinematics&&) noexcept = default;

bool UrdfRobotKinematics::loadModel(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                                    const std::vector<std::string>& link_names, std::string& err)
{
  err.clear();
  if (joint_names.empty())
  {
    err = "joint_names is empty";
    return false;
  }
  if (link_names.empty())
  {
    err = "link_names is empty";
    return false;
  }

  urdf::Model urdf_model;
  if (!urdf_model.initString(urdf_xml))
  {
    err = "failed to parse urdf_xml for collision kinematics";
    return false;
  }

  const urdf::LinkConstSharedPtr root_link = urdf_model.getRoot();
  if (!root_link)
  {
    err = "urdf model root link is missing";
    return false;
  }

  std::unordered_map<std::string, int> ordered_joint_indices;
  ordered_joint_indices.reserve(joint_names.size());
  for (std::size_t index = 0; index < joint_names.size(); ++index)
  {
    ordered_joint_indices.emplace(joint_names[index], static_cast<int>(index));
  }

  std::vector<Impl::JointNode> joints;
  joints.reserve(urdf_model.joints_.size());
  std::unordered_map<std::string, std::size_t> joint_index_by_name;
  joint_index_by_name.reserve(urdf_model.joints_.size());
  std::unordered_map<std::string, std::vector<std::size_t>> child_joint_indices_by_parent_link;
  child_joint_indices_by_parent_link.reserve(urdf_model.links_.size());

  for (const auto& [joint_name, joint] : urdf_model.joints_)
  {
    if (!joint)
    {
      continue;
    }

    Impl::JointNode node;
    node.name = joint_name;
    node.parent_link = joint->parent_link_name;
    node.child_link = joint->child_link_name;
    node.joint_type = joint->type;
    node.parent_to_joint = toEigenPose(joint->parent_to_joint_origin_transform);
    node.axis = toEigenVector(joint->axis);

    const auto ordered_it = ordered_joint_indices.find(joint_name);
    if (ordered_it != ordered_joint_indices.end())
    {
      node.ordered_joint_index = ordered_it->second;
    }

    if (joint->mimic)
    {
      node.mimic_multiplier = joint->mimic->multiplier;
      node.mimic_offset = joint->mimic->offset;
    }

    const std::size_t node_index = joints.size();
    joints.push_back(std::move(node));
    joint_index_by_name.emplace(joint_name, node_index);
    child_joint_indices_by_parent_link[joints.back().parent_link].push_back(node_index);
  }

  for (auto& joint : joints)
  {
    const urdf::JointConstSharedPtr urdf_joint = urdf_model.getJoint(joint.name);
    if (urdf_joint && urdf_joint->mimic)
    {
      const auto mimic_it = joint_index_by_name.find(urdf_joint->mimic->joint_name);
      if (mimic_it != joint_index_by_name.end())
      {
        const Impl::JointNode& source_joint = joints[mimic_it->second];
        joint.mimic_source_joint_index = source_joint.ordered_joint_index;
      }
    }
  }

  std::vector<std::string> required_link_names;
  required_link_names.reserve(link_names.size());
  std::unordered_set<std::string> unique_link_names;
  unique_link_names.reserve(link_names.size());
  for (const auto& link_name : link_names)
  {
    if (link_name.empty())
    {
      err = "collision kinematics link_names contains an empty link";
      return false;
    }
    if (!urdf_model.getLink(link_name))
    {
      err = "collision kinematics link not found in urdf: " + link_name;
      return false;
    }
    if (unique_link_names.insert(link_name).second)
    {
      required_link_names.push_back(link_name);
    }
  }

  impl_->root_link_name = root_link->name;
  impl_->expected_joint_count = joint_names.size();
  impl_->joints = std::move(joints);
  impl_->child_joint_indices_by_parent_link = std::move(child_joint_indices_by_parent_link);
  impl_->required_link_names = std::move(required_link_names);
  impl_->loaded = true;
  err.clear();
  return true;
}

bool UrdfRobotKinematics::computeLinkPoses(const std::vector<double>& joint_positions,
                                           std::unordered_map<std::string, Eigen::Isometry3d>& link_poses,
                                           std::string& err) const
{
  err.clear();
  if (!impl_->loaded)
  {
    err = "collision kinematics model is not loaded";
    return false;
  }
  if (joint_positions.size() != impl_->expected_joint_count)
  {
    err = "joint position size mismatch, expected " + std::to_string(impl_->expected_joint_count) + ", got " +
          std::to_string(joint_positions.size());
    return false;
  }

  std::vector<double> resolved_joint_values(impl_->joints.size(), 0.0);
  for (std::size_t index = 0; index < impl_->joints.size(); ++index)
  {
    const Impl::JointNode& joint = impl_->joints[index];
    if (joint.ordered_joint_index >= 0)
    {
      const std::size_t ordered_index = static_cast<std::size_t>(joint.ordered_joint_index);
      if (ordered_index >= joint_positions.size())
      {
        err = "joint position size mismatch";
        return false;
      }
      resolved_joint_values[index] = joint_positions[ordered_index];
      continue;
    }

    if (joint.mimic_source_joint_index >= 0)
    {
      const std::size_t ordered_index = static_cast<std::size_t>(joint.mimic_source_joint_index);
      if (ordered_index >= joint_positions.size())
      {
        err = "joint position size mismatch";
        return false;
      }
      resolved_joint_values[index] =
          joint_positions[ordered_index] * joint.mimic_multiplier + joint.mimic_offset;
    }
  }

  std::unordered_map<std::string, Eigen::Isometry3d> all_link_poses;
  all_link_poses.reserve(impl_->joints.size() + 1);
  all_link_poses.emplace(impl_->root_link_name, Eigen::Isometry3d::Identity());

  std::queue<std::string> links_to_visit;
  links_to_visit.push(impl_->root_link_name);
  while (!links_to_visit.empty())
  {
    const std::string parent_link = links_to_visit.front();
    links_to_visit.pop();

    const auto parent_pose_it = all_link_poses.find(parent_link);
    if (parent_pose_it == all_link_poses.end())
    {
      err = "internal error: missing parent link pose for " + parent_link;
      return false;
    }

    const auto child_joint_indices_it = impl_->child_joint_indices_by_parent_link.find(parent_link);
    if (child_joint_indices_it == impl_->child_joint_indices_by_parent_link.end())
    {
      continue;
    }

    for (const std::size_t joint_index : child_joint_indices_it->second)
    {
      const Impl::JointNode& joint = impl_->joints[joint_index];
      const Eigen::Isometry3d child_pose =
          parent_pose_it->second * joint.parent_to_joint *
          jointMotionTransform(joint.joint_type, joint.axis, resolved_joint_values[joint_index]);
      all_link_poses[joint.child_link] = child_pose;
      links_to_visit.push(joint.child_link);
    }
  }

  link_poses.clear();
  link_poses.reserve(impl_->required_link_names.size());
  for (const auto& link_name : impl_->required_link_names)
  {
    const auto pose_it = all_link_poses.find(link_name);
    if (pose_it == all_link_poses.end())
    {
      err = "failed to compute collision link pose for link: " + link_name;
      return false;
    }
    link_poses.emplace(link_name, pose_it->second);
  }

  return true;
}

bool UrdfRobotKinematics::isLoaded() const noexcept
{
  return impl_->loaded;
}

}  // namespace collision

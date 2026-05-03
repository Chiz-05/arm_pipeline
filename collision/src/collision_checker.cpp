#include "collision/collision_checker.hpp"

#include "collision/mesh_resource.hpp"
#include "collision/robot_collision_model.hpp"
#include "collision/robot_kinematics.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <Eigen/Geometry>

#include <array>
#include <cstdio>
#include <cstdint>
#include <filesystem>
#include <map>
#include <mutex>
#include <unordered_map>
#include <utility>

namespace collision
{
namespace
{

constexpr char kPlacementAreaId[] = "placement_area";
constexpr char kPlacementAreaMeshPath[] = "meshs/Placement Area Simplified2.STL";
const Eigen::Vector3d kPlacementAreaMeshScale = Eigen::Vector3d::Constant(0.001);

CollisionGeometrySpec makePlacementAreaGeometrySpec(const std::string& mesh_path)
{
  return CollisionGeometrySpec::makeMesh(mesh_path, kPlacementAreaMeshScale);
}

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

std_msgs::msg::ColorRGBA axisColor(float r, float g, float b)
{
  std_msgs::msg::ColorRGBA color;
  color.r = r;
  color.g = g;
  color.b = b;
  color.a = 0.95F;
  return color;
}

geometry_msgs::msg::Point toPointMsg(const Eigen::Vector3d& point)
{
  geometry_msgs::msg::Point msg;
  msg.x = point.x();
  msg.y = point.y();
  msg.z = point.z();
  return msg;
}

std_msgs::msg::ColorRGBA solidColor(float r, float g, float b, float a)
{
  std_msgs::msg::ColorRGBA color;
  color.r = r;
  color.g = g;
  color.b = b;
  color.a = a;
  return color;
}

std_msgs::msg::ColorRGBA groupColor(CollisionObjectGroup group, bool enabled)
{
  std_msgs::msg::ColorRGBA color;
  if (group == CollisionObjectGroup::Robot)
  {
    color.r = 0.10F;
    color.g = 0.72F;
    color.b = 0.34F;
    color.a = enabled ? 0.45F : 0.12F;
  }
  else
  {
    color.r = 0.95F;
    color.g = 0.48F;
    color.b = 0.12F;
    color.a = enabled ? 0.45F : 0.12F;
  }
  return color;
}

void appendAxisMarkers(const Eigen::Isometry3d& pose, const std::string& frame_id, const rclcpp::Time& stamp,
                       const std::string& marker_ns, int& marker_id, double axis_length, double shaft_diameter,
                       double head_diameter, double head_length,
                       visualization_msgs::msg::MarkerArray& marker_array)
{
  const Eigen::Vector3d origin = pose.translation();
  const std::array<Eigen::Vector3d, 3> axis_directions = {
      pose.linear().col(0), pose.linear().col(1), pose.linear().col(2) };
  const std::array<std_msgs::msg::ColorRGBA, 3> axis_colors = {
      axisColor(1.0F, 0.12F, 0.12F), axisColor(0.12F, 0.88F, 0.20F), axisColor(0.20F, 0.45F, 1.0F) };
  const std::array<const char*, 3> axis_names = { "x", "y", "z" };

  for (std::size_t axis_index = 0; axis_index < axis_directions.size(); ++axis_index)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = marker_ns;
    marker.id = marker_id++;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = shaft_diameter;
    marker.scale.y = head_diameter;
    marker.scale.z = head_length;
    marker.color = axis_colors[axis_index];
    marker.text = axis_names[axis_index];
    marker.points.push_back(toPointMsg(origin));
    marker.points.push_back(toPointMsg(origin + axis_directions[axis_index] * axis_length));
    marker_array.markers.push_back(std::move(marker));
  }
}

void appendPlacementAreaAxisMarkers(const CollisionObjectSpec& spec, const std::string& frame_id,
                                    const rclcpp::Time& stamp, const std::string& marker_ns, int& marker_id,
                                    visualization_msgs::msg::MarkerArray& marker_array)
{
  constexpr double kAxisLength = 0.12;
  constexpr double kAxisShaftDiameter = 0.008;
  constexpr double kAxisHeadDiameter = 0.016;
  constexpr double kAxisHeadLength = 0.024;
  appendAxisMarkers(spec.pose, frame_id, stamp, marker_ns + "/placement_area_axes", marker_id, kAxisLength,
                    kAxisShaftDiameter, kAxisHeadDiameter, kAxisHeadLength, marker_array);
}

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

struct CollisionChecker::Impl
{
  explicit Impl(CollisionSceneOptions scene_options) : scene(scene_options) {}

  mutable std::mutex model_mutex;
  RobotCollisionModel robot_collision_model;
  std::unique_ptr<RobotKinematics> robot_kinematics;

  mutable std::mutex world_mutex;
  std::map<std::string, CollisionObjectSpec> external_objects;
  std::uint64_t external_world_version{ 0 };
  std::string placement_area_mesh_path;

  mutable std::mutex scene_mutex;
  mutable CollisionScene scene;
  mutable bool scene_initialized{ false };
  mutable std::uint64_t scene_model_version{ 0 };
  mutable std::uint64_t scene_world_version{ 0 };
};

CollisionChecker::CollisionChecker(CollisionSceneOptions options) : impl_(std::make_unique<Impl>(std::move(options)))
{
}

CollisionChecker::~CollisionChecker() = default;

CollisionChecker::CollisionChecker(CollisionChecker&&) noexcept = default;

CollisionChecker& CollisionChecker::operator=(CollisionChecker&&) noexcept = default;

bool CollisionChecker::loadRobotModel(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                                      std::string& err)
{
  return loadRobotModel(urdf_xml, joint_names, "", err);
}

bool CollisionChecker::loadRobotModel(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                                      const std::string& ee_link_name, std::string& err)
{
  err.clear();
  std::fprintf(
      stderr,
      "[collision_checker] loadRobotModel: begin urdf_size=%zu joint_count=%zu ee_link=%s\n",
      urdf_xml.size(),
      joint_names.size(),
      ee_link_name.empty() ? "<empty>" : ee_link_name.c_str());
  if (urdf_xml.empty())
  {
    err = "urdf_xml is empty";
    std::fprintf(stderr, "[collision_checker] loadRobotModel: urdf_xml is empty\n");
    return false;
  }
  if (joint_names.empty())
  {
    err = "joint_names is empty";
    std::fprintf(stderr, "[collision_checker] loadRobotModel: joint_names is empty\n");
    return false;
  }

  RobotCollisionModel robot_collision_model;
  if (!robot_collision_model.loadFromUrdf(urdf_xml, joint_names, ee_link_name, err))
  {
    std::fprintf(stderr, "[collision_checker] loadRobotModel: robot collision model failed: %s\n", err.c_str());
    return false;
  }

  auto robot_kinematics = std::make_unique<UrdfRobotKinematics>();
  if (!robot_kinematics->loadModel(urdf_xml, joint_names, robot_collision_model.linkNames(), err))
  {
    std::fprintf(stderr, "[collision_checker] loadRobotModel: robot kinematics failed: %s\n", err.c_str());
    return false;
  }

  std::scoped_lock<std::mutex> lock(impl_->model_mutex);
  impl_->robot_collision_model = std::move(robot_collision_model);
  impl_->robot_kinematics = std::move(robot_kinematics);
  std::fprintf(stderr, "[collision_checker] loadRobotModel: done\n");
  return true;
}

bool CollisionChecker::ensurePlacementAreaMeshPath(std::string& err) const
{
  if (!impl_->placement_area_mesh_path.empty())
  {
    err.clear();
    return true;
  }

  try
  {
    const std::string share_dir = ament_index_cpp::get_package_share_directory("collision");
    const std::filesystem::path mesh_path = std::filesystem::path(share_dir) / kPlacementAreaMeshPath;
    if (!std::filesystem::exists(mesh_path))
    {
      err = "placement area mesh does not exist: " + mesh_path.string();
      return false;
    }
    impl_->placement_area_mesh_path = mesh_path.string();
    err.clear();
    return true;
  }
  catch (const std::exception& ex)
  {
    err = std::string("failed to resolve placement area mesh: ") + ex.what();
    return false;
  }
}

bool CollisionChecker::computeRobotObjectPoses(const std::vector<double>& joint_positions,
                                               std::unordered_map<std::string, Eigen::Isometry3d>& poses,
                                               std::string& err) const
{
  std::scoped_lock<std::mutex> lock(impl_->model_mutex);
  if (!impl_->robot_collision_model.isLoaded())
  {
    err = "collision robot model is not loaded";
    return false;
  }
  if (!impl_->robot_kinematics || !impl_->robot_kinematics->isLoaded())
  {
    err = "collision robot kinematics is not loaded";
    return false;
  }

  std::unordered_map<std::string, Eigen::Isometry3d> link_poses;
  if (!impl_->robot_kinematics->computeLinkPoses(joint_positions, link_poses, err))
  {
    return false;
  }

  poses.clear();
  poses.reserve(impl_->robot_collision_model.entries().size());
  for (const auto& entry : impl_->robot_collision_model.entries())
  {
    const auto link_pose_it = link_poses.find(entry.link_name);
    if (link_pose_it == link_poses.end())
    {
      err = "missing collision link pose for link: " + entry.link_name;
      return false;
    }
    poses[entry.id] = link_pose_it->second * entry.origin;
  }

  err.clear();
  return true;
}

bool CollisionChecker::fillTriangleListMarker(const CollisionGeometrySpec& geometry,
                                              visualization_msgs::msg::Marker& marker) const
{
  if (geometry.type != CollisionGeometryType::Mesh)
  {
    return false;
  }

  std::vector<geometry_msgs::msg::Point> points;
  std::string err;
  if (!fetchMeshTrianglePoints(geometry, points, err))
  {
    return false;
  }

  marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.points = std::move(points);
  return true;
}

bool CollisionChecker::warmupPlacementAreaVisualization(std::string& err) const
{
  if (!ensurePlacementAreaMeshPath(err))
  {
    return false;
  }

  std::vector<geometry_msgs::msg::Point> points;
  return fetchMeshTrianglePoints(makePlacementAreaGeometrySpec(impl_->placement_area_mesh_path), points, err);
}

bool CollisionChecker::setPlacementAreaPose(const Eigen::Isometry3d& pose, std::string& err)
{
  if (!pose.matrix().allFinite())
  {
    err = "placement area pose contains non-finite values";
    return false;
  }
  if (!ensurePlacementAreaMeshPath(err))
  {
    return false;
  }

  CollisionObjectSpec spec;
  spec.id = kPlacementAreaId;
  spec.group = CollisionObjectGroup::World;
  spec.geometry = makePlacementAreaGeometrySpec(impl_->placement_area_mesh_path);
  spec.pose = pose;
  spec.enabled = true;
  return upsertExternalObject(std::move(spec), err);
}

void CollisionChecker::clearPlacementArea()
{
  (void)removeExternalObject(kPlacementAreaId);
}

bool CollisionChecker::upsertExternalObject(CollisionObjectSpec spec, std::string& err)
{
  spec.group = CollisionObjectGroup::World;
  if (spec.id.empty())
  {
    err = "external collision object id is empty";
    return false;
  }

  std::scoped_lock<std::mutex> lock(impl_->world_mutex);
  impl_->external_objects[spec.id] = std::move(spec);
  ++impl_->external_world_version;
  err.clear();
  return true;
}

bool CollisionChecker::removeExternalObject(const std::string& id)
{
  std::scoped_lock<std::mutex> lock(impl_->world_mutex);
  const bool removed = impl_->external_objects.erase(id) > 0;
  if (removed)
  {
    ++impl_->external_world_version;
  }
  return removed;
}

void CollisionChecker::clearExternalObjects()
{
  std::scoped_lock<std::mutex> lock(impl_->world_mutex);
  if (!impl_->external_objects.empty())
  {
    impl_->external_objects.clear();
    ++impl_->external_world_version;
  }
}

std::uint64_t CollisionChecker::externalWorldVersion() const
{
  std::scoped_lock<std::mutex> lock(impl_->world_mutex);
  return impl_->external_world_version;
}

std::vector<CollisionObjectSpec> CollisionChecker::externalObjects() const
{
  std::vector<CollisionObjectSpec> objects;
  std::scoped_lock<std::mutex> lock(impl_->world_mutex);
  objects.reserve(impl_->external_objects.size());
  for (const auto& [_, spec] : impl_->external_objects)
  {
    objects.push_back(spec);
  }
  return objects;
}

visualization_msgs::msg::MarkerArray CollisionChecker::makeFoxgloveMarkers(
    const std::string& frame_id, const rclcpp::Time& stamp, const std::string& marker_ns,
    bool clear_previous, const std::vector<double>* robot_joint_positions) const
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

  const auto external_specs = externalObjects();
  for (const auto& spec : external_specs)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = marker_ns + "/external";
    marker.id = marker_id++;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = toPoseMsg(spec.pose);
    marker.color = groupColor(spec.group, spec.enabled);
    marker.text = spec.id;
    if (!fillTriangleListMarker(spec.geometry, marker))
    {
      fillMarkerScale(spec.geometry, marker);
    }
    marker_array.markers.push_back(std::move(marker));

    if (spec.id == kPlacementAreaId)
    {
      appendPlacementAreaAxisMarkers(spec, frame_id, stamp, marker_ns, marker_id, marker_array);
    }
  }

  if (robot_joint_positions != nullptr)
  {
    std::unordered_map<std::string, Eigen::Isometry3d> poses;
    std::string err;
    if (computeRobotObjectPoses(*robot_joint_positions, poses, err))
    {
      std::vector<RobotCollisionModel::Entry> robot_entries;
      {
        std::scoped_lock<std::mutex> lock(impl_->model_mutex);
        robot_entries = impl_->robot_collision_model.entries();
      }

      for (const auto& entry : robot_entries)
      {
        const auto pose_it = poses.find(entry.id);
        if (pose_it == poses.end())
        {
          continue;
        }

        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = frame_id;
        marker.header.stamp = stamp;
        marker.ns = marker_ns + "/robot";
        marker.id = marker_id++;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose = toPoseMsg(pose_it->second);
        marker.color = groupColor(CollisionObjectGroup::Robot, true);
        marker.text = entry.id;
        if (!fillTriangleListMarker(entry.geometry, marker))
        {
          fillMarkerScale(entry.geometry, marker);
        }
        marker_array.markers.push_back(std::move(marker));
      }
    }
  }

  return marker_array;
}

visualization_msgs::msg::MarkerArray CollisionChecker::makeRobotMarkersForJointPositions(
    const std::vector<double>& joint_positions, const std::string& frame_id, const rclcpp::Time& stamp,
    const std::string& marker_ns, bool clear_previous) const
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

  std::unordered_map<std::string, Eigen::Isometry3d> poses;
  std::string err;
  if (!computeRobotObjectPoses(joint_positions, poses, err))
  {
    return marker_array;
  }

  std::vector<RobotCollisionModel::Entry> robot_entries;
  {
    std::scoped_lock<std::mutex> lock(impl_->model_mutex);
    robot_entries = impl_->robot_collision_model.entries();
  }

  for (const auto& entry : robot_entries)
  {
    const auto pose_it = poses.find(entry.id);
    if (pose_it == poses.end())
    {
      continue;
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id;
    marker.header.stamp = stamp;
    marker.ns = marker_ns + "/robot";
    marker.id = marker_id++;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose = toPoseMsg(pose_it->second);
    marker.color = groupColor(CollisionObjectGroup::Robot, true);
    marker.text = entry.id;
    if (!fillTriangleListMarker(entry.geometry, marker))
    {
      fillMarkerScale(entry.geometry, marker);
    }
    marker_array.markers.push_back(std::move(marker));
  }

  return marker_array;
}

visualization_msgs::msg::MarkerArray CollisionChecker::makeVisionPoseMarkers(
    const Eigen::Isometry3d& pose, const std::string& frame_id, const rclcpp::Time& stamp,
    const std::string& marker_ns, bool clear_previous) const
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

  if (!pose.matrix().allFinite())
  {
    return marker_array;
  }

  visualization_msgs::msg::Marker sphere_marker;
  sphere_marker.header.frame_id = frame_id;
  sphere_marker.header.stamp = stamp;
  sphere_marker.ns = marker_ns + "/vision";
  sphere_marker.id = marker_id++;
  sphere_marker.action = visualization_msgs::msg::Marker::ADD;
  sphere_marker.type = visualization_msgs::msg::Marker::SPHERE;
  sphere_marker.pose = toPoseMsg(pose);
  sphere_marker.scale.x = 0.02;
  sphere_marker.scale.y = 0.02;
  sphere_marker.scale.z = 0.02;
  sphere_marker.color = solidColor(1.0F, 0.90F, 0.10F, 0.95F);
  sphere_marker.text = "VisionUnitPose";
  marker_array.markers.push_back(std::move(sphere_marker));

  appendAxisMarkers(pose, frame_id, stamp, marker_ns + "/vision_axes", marker_id, 0.10, 0.005, 0.012, 0.018,
                    marker_array);

  visualization_msgs::msg::Marker text_marker;
  text_marker.header.frame_id = frame_id;
  text_marker.header.stamp = stamp;
  text_marker.ns = marker_ns + "/vision";
  text_marker.id = marker_id++;
  text_marker.action = visualization_msgs::msg::Marker::ADD;
  text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text_marker.pose.position = toPointMsg(pose.translation() + Eigen::Vector3d(0.0, 0.0, 0.05));
  text_marker.pose.orientation.w = 1.0;
  text_marker.scale.z = 0.03;
  text_marker.color = solidColor(1.0F, 0.96F, 0.68F, 0.98F);
  text_marker.text = "VisionUnitPose";
  marker_array.markers.push_back(std::move(text_marker));

  return marker_array;
}

bool CollisionChecker::rebuildScene(std::string& err) const
{
  std::vector<RobotCollisionModel::Entry> robot_entries;
  std::uint64_t model_version = 0;
  {
    std::scoped_lock<std::mutex> lock(impl_->model_mutex);
    if (!impl_->robot_collision_model.isLoaded())
    {
      err = "collision robot model is not loaded";
      return false;
    }
    robot_entries = impl_->robot_collision_model.entries();
    model_version = impl_->robot_collision_model.version();
  }

  std::vector<CollisionObjectSpec> externals;
  std::uint64_t world_version = 0;
  {
    std::scoped_lock<std::mutex> lock(impl_->world_mutex);
    externals.reserve(impl_->external_objects.size());
    for (const auto& [_, spec] : impl_->external_objects)
    {
      externals.push_back(spec);
    }
    world_version = impl_->external_world_version;
  }

  impl_->scene.clear();
  for (const auto& entry : robot_entries)
  {
    CollisionObjectSpec spec;
    spec.id = entry.id;
    spec.group = CollisionObjectGroup::Robot;
    spec.check_priority = entry.check_priority;
    spec.geometry = entry.geometry;
    spec.pose = Eigen::Isometry3d::Identity();
    if (!impl_->scene.upsertObject(std::move(spec), err))
    {
      return false;
    }
  }

  for (const auto& spec : externals)
  {
    if (!impl_->scene.upsertObject(spec, err))
    {
      return false;
    }
  }

  impl_->scene_initialized = true;
  impl_->scene_model_version = model_version;
  impl_->scene_world_version = world_version;
  err.clear();
  return true;
}

bool CollisionChecker::ensureSceneReady(std::string& err) const
{
  const bool needs_rebuild = [&]() {
    std::scoped_lock<std::mutex> model_lock(impl_->model_mutex);
    std::scoped_lock<std::mutex> world_lock(impl_->world_mutex);
    return !impl_->scene_initialized || impl_->scene_model_version != impl_->robot_collision_model.version() ||
           impl_->scene_world_version != impl_->external_world_version;
  }();
  if (!needs_rebuild)
  {
    err.clear();
    return true;
  }
  return rebuildScene(err);
}

bool CollisionChecker::applyRobotState(const std::vector<double>& joint_positions, std::string& err) const
{
  std::unordered_map<std::string, Eigen::Isometry3d> poses;
  if (!computeRobotObjectPoses(joint_positions, poses, err))
  {
    return false;
  }

  for (const auto& [id, pose] : poses)
  {
    if (!impl_->scene.setPose(id, pose))
    {
      err = "failed to update collision pose for object: " + id;
      return false;
    }
  }

  err.clear();
  return true;
}

bool CollisionChecker::checkWithPolicy(const std::vector<double>& joint_positions, CollisionCheckPolicy policy,
                                       StateCollisionCheckResult& result) const
{
  result = StateCollisionCheckResult{};

  std::scoped_lock<std::mutex> lock(impl_->scene_mutex);
  std::string err;
  if (!ensureSceneReady(err) || !applyRobotState(joint_positions, err))
  {
    result.collision_free = false;
    result.message = err;
    return false;
  }

  CollisionCheckResult collision_result;
  impl_->scene.checkRobotWorldCollision(collision_result, policy);

  result.collision_free = collision_result.collision_free;
  result.pairs = std::move(collision_result.pairs);
  if (result.collision_free)
  {
    result.message = "collision free";
  }
  else
  {
    result.message = collision_result.message;
  }
  return result.collision_free;
}

bool CollisionChecker::checkState(const std::vector<double>& joint_positions, StateCollisionCheckResult& result) const
{
  return checkWithPolicy(joint_positions, CollisionCheckPolicy::FastReject, result);
}

bool CollisionChecker::checkTrajectory(const std::vector<std::vector<double>>& trajectory,
                                       TrajectoryCollisionCheckResult& result) const
{
  return checkTrajectoryWithPolicy(trajectory, CollisionCheckPolicy::FastReject, true, result);
}

bool CollisionChecker::checkTrajectoryAll(const std::vector<std::vector<double>>& trajectory,
                                          TrajectoryCollisionCheckResult& result) const
{
  return checkTrajectoryWithPolicy(trajectory, CollisionCheckPolicy::CollectAll, false, result);
}

bool CollisionChecker::checkTrajectoryWithPolicy(const std::vector<std::vector<double>>& trajectory,
                                                 CollisionCheckPolicy policy, bool stop_at_first_hit,
                                                 TrajectoryCollisionCheckResult& result,
                                                 const CancelCheck& should_cancel) const
{
  result = TrajectoryCollisionCheckResult{};
  result.first_collision_index = trajectory.size();

  std::scoped_lock<std::mutex> lock(impl_->scene_mutex);
  std::string err;
  if (!ensureSceneReady(err))
  {
    result.collision_free = false;
    result.message = err;
    return false;
  }

  for (std::size_t index = 0; index < trajectory.size(); ++index)
  {
    if (should_cancel && should_cancel())
    {
      result.collision_free = false;
      result.canceled = true;
      result.message = "canceled";
      result.first_collision_index = index;
      return false;
    }

    if (!applyRobotState(trajectory[index], err))
    {
      result.collision_free = false;
      result.message = err;
      result.first_collision_index = index;
      return false;
    }

    CollisionCheckResult collision_result;
    impl_->scene.checkRobotWorldCollision(collision_result, policy);

    if (!collision_result.collision_free)
    {
      result.collision_free = false;
      if (result.first_collision_pairs.empty())
      {
        result.first_collision_index = index;
        result.first_collision_joints = trajectory[index];
        result.first_collision_pairs = collision_result.pairs;
        result.message = collision_result.message;
      }

      result.collision_indices.push_back(index);
      result.collision_joints.push_back(trajectory[index]);
      result.collision_pairs.insert(result.collision_pairs.end(), collision_result.pairs.begin(),
                                    collision_result.pairs.end());

      if (stop_at_first_hit)
      {
        return false;
      }
    }
  }

  if (result.collision_free)
  {
    result.message = "collision free";
    return true;
  }
  return false;
}

}  // namespace collision

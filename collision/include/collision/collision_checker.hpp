#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "collision/coal_scene.hpp"
#include <visualization_msgs/msg/marker_array.hpp>

namespace collision
{

struct StateCollisionCheckResult
{
  bool collision_free{ true };
  bool canceled{ false };
  std::vector<CollisionPair> pairs;
  std::string message;
};

struct TrajectoryCollisionCheckResult
{
  bool collision_free{ true };
  bool canceled{ false };
  std::size_t first_collision_index{ 0 };
  std::vector<double> first_collision_joints;
  std::vector<CollisionPair> first_collision_pairs;
  std::vector<std::size_t> collision_indices;
  std::vector<std::vector<double>> collision_joints;
  std::vector<CollisionPair> collision_pairs;
  std::string message;
};

class CollisionChecker
{
public:
  using CancelCheck = std::function<bool()>;

  explicit CollisionChecker(CollisionSceneOptions options = {});
  ~CollisionChecker();

  CollisionChecker(const CollisionChecker&) = delete;
  CollisionChecker& operator=(const CollisionChecker&) = delete;
  CollisionChecker(CollisionChecker&&) noexcept;
  CollisionChecker& operator=(CollisionChecker&&) noexcept;

  bool loadRobotModel(const std::string& urdf_xml, const std::vector<std::string>& joint_names, std::string& err);
  bool loadRobotModel(const std::string& urdf_xml, const std::vector<std::string>& joint_names,
                      const std::string& ee_link_name, std::string& err);

  bool warmupPlacementAreaVisualization(std::string& err) const;
  bool setPlacementAreaPose(const Eigen::Isometry3d& pose, std::string& err);
  void clearPlacementArea();

  bool upsertExternalObject(CollisionObjectSpec spec, std::string& err);
  bool removeExternalObject(const std::string& id);
  void clearExternalObjects();
  std::uint64_t externalWorldVersion() const;
  std::vector<CollisionObjectSpec> externalObjects() const;
  visualization_msgs::msg::MarkerArray makeFoxgloveMarkers(
      const std::string& frame_id, const rclcpp::Time& stamp, const std::string& marker_ns = "collision",
      bool clear_previous = true, const std::vector<double>* robot_joint_positions = nullptr) const;
  visualization_msgs::msg::MarkerArray makeRobotMarkersForJointPositions(
      const std::vector<double>& joint_positions, const std::string& frame_id, const rclcpp::Time& stamp,
      const std::string& marker_ns = "collision_debug", bool clear_previous = true) const;
  visualization_msgs::msg::MarkerArray makeVisionPoseMarkers(
      const Eigen::Isometry3d& pose, const std::string& frame_id, const rclcpp::Time& stamp,
      const std::string& marker_ns = "collision_debug", bool clear_previous = false) const;

  bool checkState(const std::vector<double>& joint_positions, StateCollisionCheckResult& result) const;
  bool checkTrajectory(const std::vector<std::vector<double>>& trajectory,
                       TrajectoryCollisionCheckResult& result) const;
  bool checkTrajectoryAll(const std::vector<std::vector<double>>& trajectory,
                          TrajectoryCollisionCheckResult& result) const;

private:
  struct Impl;

  bool ensurePlacementAreaMeshPath(std::string& err) const;
  bool computeRobotObjectPoses(const std::vector<double>& joint_positions,
                               std::unordered_map<std::string, Eigen::Isometry3d>& poses, std::string& err) const;
  bool fillTriangleListMarker(const CollisionGeometrySpec& geometry,
                              visualization_msgs::msg::Marker& marker) const;
  bool ensureSceneReady(std::string& err) const;
  bool rebuildScene(std::string& err) const;
  bool applyRobotState(const std::vector<double>& joint_positions, std::string& err) const;
  bool checkWithPolicy(const std::vector<double>& joint_positions, CollisionCheckPolicy policy,
                       StateCollisionCheckResult& result) const;
  bool checkTrajectoryWithPolicy(const std::vector<std::vector<double>>& trajectory, CollisionCheckPolicy policy,
                                 bool stop_at_first_hit, TrajectoryCollisionCheckResult& result,
                                 const CancelCheck& should_cancel = {}) const;

  std::unique_ptr<Impl> impl_;
};

}  // namespace collision

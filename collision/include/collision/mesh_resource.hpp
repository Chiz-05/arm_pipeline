#pragma once

#include <memory>
#include <string>
#include <vector>

#include "collision/coal_scene.hpp"
#include <geometry_msgs/msg/point.hpp>

namespace collision
{

std::string normalizeMeshPath(const std::string& path);
std::string meshResourceUri(const std::string& mesh_path);

bool resolveMeshPath(const std::string& mesh_uri, std::string& mesh_path, std::string& err);
bool fetchCollisionGeometry(const CollisionGeometrySpec& spec, std::shared_ptr<coal::CollisionGeometry>& geometry,
                            std::string& err);
bool fetchMeshTrianglePoints(const CollisionGeometrySpec& spec, std::vector<geometry_msgs::msg::Point>& points,
                             std::string& err);

}  // namespace collision

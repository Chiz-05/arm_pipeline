#include "collision/mesh_resource.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <coal/BV/OBBRSS.h>
#include <coal/BVH/BVH_model.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <regex>
#include <sstream>
#include <unordered_map>
#include <utility>

namespace collision
{
namespace
{

struct MeshGeometryData
{
  std::vector<coal::Vec3s> vertices;
  std::vector<coal::Triangle32> triangles;
  std::vector<geometry_msgs::msg::Point> triangle_points;
};

struct GeometryCacheEntry
{
  std::shared_ptr<coal::CollisionGeometry> geometry;
  std::vector<geometry_msgs::msg::Point> triangle_points;
};

std::mutex g_geometry_cache_mutex;
std::unordered_map<std::string, GeometryCacheEntry> g_geometry_cache;

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool positiveVec3(const Eigen::Vector3d& value)
{
  return positive(value.x()) && positive(value.y()) && positive(value.z());
}

std::string toLower(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
    return static_cast<char>(std::tolower(ch));
  });
  return value;
}

geometry_msgs::msg::Point toPointMsg(const Eigen::Vector3d& point)
{
  geometry_msgs::msg::Point msg;
  msg.x = point.x();
  msg.y = point.y();
  msg.z = point.z();
  return msg;
}

std::string geometryCacheKey(const CollisionGeometrySpec& spec)
{
  std::ostringstream oss;
  switch (spec.type)
  {
    case CollisionGeometryType::Box:
      oss << "box:" << spec.size.x() << "," << spec.size.y() << "," << spec.size.z();
      break;
    case CollisionGeometryType::Sphere:
      oss << "sphere:" << spec.radius;
      break;
    case CollisionGeometryType::Capsule:
      oss << "capsule:" << spec.radius << "," << spec.length;
      break;
    case CollisionGeometryType::Cylinder:
      oss << "cylinder:" << spec.radius << "," << spec.length;
      break;
    case CollisionGeometryType::Mesh:
      oss << "mesh:" << normalizeMeshPath(spec.mesh_path) << "#" << spec.mesh_scale.x() << "," << spec.mesh_scale.y()
          << "," << spec.mesh_scale.z();
      break;
  }
  return oss.str();
}

bool appendTriangle(const std::array<Eigen::Vector3d, 3>& triangle, const Eigen::Vector3d& scale, MeshGeometryData& mesh,
                    std::string& err)
{
  if (!positiveVec3(scale))
  {
    err = "mesh scale must be positive finite";
    return false;
  }

  constexpr std::size_t kTriangleVertexCount = 3;
  const std::size_t base_index = mesh.vertices.size();
  if (base_index > static_cast<std::size_t>((std::numeric_limits<std::uint32_t>::max)() - kTriangleVertexCount))
  {
    err = "mesh has too many vertices for Triangle32 indices";
    return false;
  }

  for (const Eigen::Vector3d& vertex : triangle)
  {
    if (!vertex.allFinite())
    {
      err = "mesh contains non-finite vertex coordinates";
      return false;
    }

    const Eigen::Vector3d scaled = vertex.cwiseProduct(scale);
    mesh.vertices.emplace_back(scaled.x(), scaled.y(), scaled.z());
    mesh.triangle_points.push_back(toPointMsg(scaled));
  }

  mesh.triangles.emplace_back(
      static_cast<std::uint32_t>(base_index + 0), static_cast<std::uint32_t>(base_index + 1),
      static_cast<std::uint32_t>(base_index + 2));
  return true;
}

bool isLikelyBinaryStl(const std::filesystem::path& path, std::string& err)
{
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  if (!input)
  {
    err = "failed to open mesh file";
    return false;
  }

  const std::streamoff file_size = input.tellg();
  if (file_size < 84)
  {
    err = "mesh file is too small to be a valid STL";
    return false;
  }

  input.seekg(80, std::ios::beg);
  std::uint32_t triangle_count = 0;
  input.read(reinterpret_cast<char*>(&triangle_count), sizeof(triangle_count));
  if (!input)
  {
    err = "failed to read STL triangle count";
    return false;
  }

  const std::uint64_t expected_size = 84ULL + static_cast<std::uint64_t>(triangle_count) * 50ULL;
  return expected_size == static_cast<std::uint64_t>(file_size);
}

bool loadBinaryStl(const std::filesystem::path& path, const Eigen::Vector3d& scale, MeshGeometryData& mesh,
                   std::string& err)
{
  std::ifstream input(path, std::ios::binary);
  if (!input)
  {
    err = "failed to open mesh file";
    return false;
  }

  char header[80] = {};
  input.read(header, sizeof(header));
  std::uint32_t triangle_count = 0;
  input.read(reinterpret_cast<char*>(&triangle_count), sizeof(triangle_count));
  if (!input)
  {
    err = "failed to read STL header";
    return false;
  }

  mesh.vertices.reserve(static_cast<std::size_t>(triangle_count) * 3U);
  mesh.triangles.reserve(static_cast<std::size_t>(triangle_count));
  mesh.triangle_points.reserve(static_cast<std::size_t>(triangle_count) * 3U);
  for (std::uint32_t tri_index = 0; tri_index < triangle_count; ++tri_index)
  {
    float normal[3] = {};
    float raw_vertices[9] = {};
    std::uint16_t attribute_count = 0;
    input.read(reinterpret_cast<char*>(normal), sizeof(normal));
    input.read(reinterpret_cast<char*>(raw_vertices), sizeof(raw_vertices));
    input.read(reinterpret_cast<char*>(&attribute_count), sizeof(attribute_count));
    if (!input)
    {
      err = "unexpected end of binary STL";
      return false;
    }

    const std::array<Eigen::Vector3d, 3> triangle = {
        Eigen::Vector3d(raw_vertices[0], raw_vertices[1], raw_vertices[2]),
        Eigen::Vector3d(raw_vertices[3], raw_vertices[4], raw_vertices[5]),
        Eigen::Vector3d(raw_vertices[6], raw_vertices[7], raw_vertices[8]),
    };
    if (!appendTriangle(triangle, scale, mesh, err))
    {
      return false;
    }
  }

  return true;
}

bool loadAsciiStl(const std::filesystem::path& path, const Eigen::Vector3d& scale, MeshGeometryData& mesh,
                  std::string& err)
{
  std::ifstream input(path);
  if (!input)
  {
    err = "failed to open mesh file";
    return false;
  }

  std::string line;
  std::array<Eigen::Vector3d, 3> triangle;
  std::size_t vertex_count = 0;
  while (std::getline(input, line))
  {
    std::istringstream iss(line);
    std::string keyword;
    iss >> keyword;
    if (keyword != "vertex")
    {
      continue;
    }

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (!(iss >> x >> y >> z))
    {
      err = "failed to parse ASCII STL vertex";
      return false;
    }

    triangle[vertex_count++] = Eigen::Vector3d(x, y, z);
    if (vertex_count == triangle.size())
    {
      if (!appendTriangle(triangle, scale, mesh, err))
      {
        return false;
      }
      vertex_count = 0;
    }
  }

  if (vertex_count != 0)
  {
    err = "ASCII STL ended with incomplete triangle";
    return false;
  }

  return true;
}

bool readTextFile(const std::filesystem::path& path, std::string& content, std::string& err)
{
  std::ifstream input(path);
  if (!input)
  {
    err = "failed to open mesh file";
    return false;
  }

  std::ostringstream buffer;
  buffer << input.rdbuf();
  if (!input.good() && !input.eof())
  {
    err = "failed to read mesh file";
    return false;
  }

  content = buffer.str();
  return true;
}

bool parseDoubleList(const std::string& text, std::vector<double>& values)
{
  values.clear();
  std::istringstream input(text);
  double value = 0.0;
  while (input >> value)
  {
    values.push_back(value);
  }
  return !values.empty() || text.find_first_not_of(" \t\r\n") == std::string::npos;
}

bool parseIntList(const std::string& text, std::vector<int>& values)
{
  values.clear();
  std::istringstream input(text);
  int value = 0;
  while (input >> value)
  {
    values.push_back(value);
  }
  return !values.empty() || text.find_first_not_of(" \t\r\n") == std::string::npos;
}

std::string transformUpAxis(std::string axis)
{
  axis.erase(std::remove_if(axis.begin(), axis.end(), [](unsigned char ch) {
               return std::isspace(ch) != 0;
             }),
             axis.end());
  return axis;
}

Eigen::Vector3d applyColladaAxisTransform(const Eigen::Vector3d& vertex, const std::string& up_axis)
{
  if (up_axis == "Y_UP")
  {
    return Eigen::Vector3d(vertex.x(), -vertex.z(), vertex.y());
  }
  return vertex;
}

bool loadDaeMesh(const std::filesystem::path& path, const Eigen::Vector3d& scale, MeshGeometryData& mesh,
                 std::string& err)
{
  std::string xml;
  if (!readTextFile(path, xml, err))
  {
    return false;
  }

  double unit_scale = 1.0;
  {
    const std::regex unit_regex(R"dae(<unit\b[^>]*meter="([^"]+)")dae");
    std::smatch match;
    if (std::regex_search(xml, match, unit_regex))
    {
      try
      {
        unit_scale = std::stod(match[1].str());
      }
      catch (const std::exception&)
      {
        err = "failed to parse DAE unit meter";
        return false;
      }
    }
  }

  std::string up_axis = "Z_UP";
  {
    const std::regex axis_regex(R"(<up_axis>\s*([^<]+)\s*</up_axis>)");
    std::smatch match;
    if (std::regex_search(xml, match, axis_regex))
    {
      up_axis = transformUpAxis(match[1].str());
    }
  }
  if (up_axis != "Z_UP" && up_axis != "Y_UP")
  {
    err = "only Z_UP and Y_UP DAE meshes are currently supported";
    return false;
  }

  std::unordered_map<std::string, std::vector<Eigen::Vector3d>> position_sources;
  {
    const std::regex source_regex(R"dae(<source\b[^>]*id="([^"]+)"[^>]*>([\s\S]*?)</source>)dae");
    const std::regex float_array_regex(R"dae(<float_array\b[^>]*>([\s\S]*?)</float_array>)dae");
    const std::regex accessor_regex(R"dae(<accessor\b[^>]*stride="([0-9]+)")dae");
    for (std::sregex_iterator it(xml.begin(), xml.end(), source_regex), end; it != end; ++it)
    {
      const std::string source_id = (*it)[1].str();
      const std::string body = (*it)[2].str();

      std::smatch float_match;
      if (!std::regex_search(body, float_match, float_array_regex))
      {
        continue;
      }

      std::vector<double> raw_values;
      if (!parseDoubleList(float_match[1].str(), raw_values))
      {
        err = "failed to parse DAE float_array";
        return false;
      }

      std::size_t stride = 3;
      std::smatch accessor_match;
      if (std::regex_search(body, accessor_match, accessor_regex))
      {
        stride = static_cast<std::size_t>(std::stoul(accessor_match[1].str()));
      }
      if (stride < 3 || raw_values.size() % stride != 0)
      {
        continue;
      }

      auto& positions = position_sources[source_id];
      positions.reserve(raw_values.size() / stride);
      for (std::size_t index = 0; index < raw_values.size(); index += stride)
      {
        Eigen::Vector3d vertex(raw_values[index + 0], raw_values[index + 1], raw_values[index + 2]);
        vertex = applyColladaAxisTransform(vertex, up_axis) * unit_scale;
        positions.push_back(vertex);
      }
    }
  }

  std::unordered_map<std::string, std::string> vertices_to_positions;
  {
    const std::regex vertices_regex(R"dae(<vertices\b[^>]*id="([^"]+)"[^>]*>([\s\S]*?)</vertices>)dae");
    const std::regex input_regex(R"dae(<input\b[^>]*semantic="POSITION"[^>]*source="#([^"]+)")dae");
    for (std::sregex_iterator it(xml.begin(), xml.end(), vertices_regex), end; it != end; ++it)
    {
      const std::string vertices_id = (*it)[1].str();
      const std::string body = (*it)[2].str();
      std::smatch input_match;
      if (std::regex_search(body, input_match, input_regex))
      {
        vertices_to_positions[vertices_id] = input_match[1].str();
      }
    }
  }

  mesh = MeshGeometryData{};
  const std::regex triangles_regex(R"dae(<triangles\b[^>]*>([\s\S]*?)</triangles>)dae");
  const std::regex input_regex(
      R"dae(<input\b[^>]*semantic="([^"]+)"[^>]*source="#([^"]+)"[^>]*offset="([0-9]+)")dae");
  const std::regex p_regex(R"dae(<p>\s*([\s\S]*?)\s*</p>)dae");
  for (std::sregex_iterator it(xml.begin(), xml.end(), triangles_regex), end; it != end; ++it)
  {
    const std::string body = (*it)[1].str();

    std::size_t stride = 0;
    std::size_t vertex_offset = std::numeric_limits<std::size_t>::max();
    std::string position_source_id;
    for (std::sregex_iterator input_it(body.begin(), body.end(), input_regex), input_end; input_it != input_end;
         ++input_it)
    {
      const std::string semantic = (*input_it)[1].str();
      const std::string source_id = (*input_it)[2].str();
      const std::size_t offset = static_cast<std::size_t>(std::stoul((*input_it)[3].str()));
      stride = std::max(stride, offset + 1U);

      if (semantic == "VERTEX")
      {
        const auto source_it = vertices_to_positions.find(source_id);
        if (source_it != vertices_to_positions.end())
        {
          position_source_id = source_it->second;
          vertex_offset = offset;
        }
      }
      else if (semantic == "POSITION")
      {
        position_source_id = source_id;
        vertex_offset = offset;
      }
    }

    if (position_source_id.empty() || vertex_offset == std::numeric_limits<std::size_t>::max() || stride == 0)
    {
      continue;
    }

    const auto positions_it = position_sources.find(position_source_id);
    if (positions_it == position_sources.end())
    {
      err = "DAE triangles reference missing POSITION source";
      return false;
    }

    std::smatch p_match;
    if (!std::regex_search(body, p_match, p_regex))
    {
      continue;
    }

    std::vector<int> indices;
    if (!parseIntList(p_match[1].str(), indices))
    {
      err = "failed to parse DAE triangle indices";
      return false;
    }
    if (indices.size() % (stride * 3U) != 0)
    {
      err = "DAE triangle index buffer has invalid length";
      return false;
    }

    const auto& positions = positions_it->second;
    for (std::size_t index = 0; index < indices.size(); index += stride * 3U)
    {
      std::array<Eigen::Vector3d, 3> triangle;
      for (std::size_t vertex_index = 0; vertex_index < 3; ++vertex_index)
      {
        const int raw_index = indices[index + vertex_index * stride + vertex_offset];
        if (raw_index < 0 || static_cast<std::size_t>(raw_index) >= positions.size())
        {
          err = "DAE triangle index is out of bounds";
          return false;
        }
        triangle[vertex_index] = positions[static_cast<std::size_t>(raw_index)];
      }

      if (!appendTriangle(triangle, scale, mesh, err))
      {
        return false;
      }
    }
  }

  if (mesh.triangles.empty())
  {
    err = "DAE mesh contains no triangles";
    return false;
  }
  return true;
}

bool loadMeshGeometry(const std::string& mesh_path, const Eigen::Vector3d& scale, MeshGeometryData& mesh,
                      std::string& err)
{
  err.clear();
  mesh = MeshGeometryData{};

  if (mesh_path.empty())
  {
    err = "mesh path is empty";
    return false;
  }

  const std::filesystem::path path(mesh_path);
  if (!std::filesystem::exists(path))
  {
    err = "mesh file does not exist";
    return false;
  }
  if (!std::filesystem::is_regular_file(path))
  {
    err = "mesh path is not a regular file";
    return false;
  }

  const std::string extension = toLower(path.extension().string());
  if (extension == ".stl")
  {
    std::string detect_err;
    const bool binary = isLikelyBinaryStl(path, detect_err);
    if (!detect_err.empty())
    {
      err = detect_err;
      return false;
    }

    const bool ok = binary ? loadBinaryStl(path, scale, mesh, err) : loadAsciiStl(path, scale, mesh, err);
    if (!ok)
    {
      return false;
    }
  }
  else if (extension == ".dae")
  {
    if (!loadDaeMesh(path, scale, mesh, err))
    {
      return false;
    }
  }
  else
  {
    err = "only STL and DAE mesh files are currently supported";
    return false;
  }

  if (mesh.triangles.empty())
  {
    err = "mesh contains no triangles";
    return false;
  }

  return true;
}

bool buildCollisionGeometry(const CollisionGeometrySpec& spec, GeometryCacheEntry& entry, std::string& err)
{
  switch (spec.type)
  {
    case CollisionGeometryType::Box:
      if (!positive(spec.size.x()) || !positive(spec.size.y()) || !positive(spec.size.z()))
      {
        err = "box size must be positive finite";
        return false;
      }
      entry.geometry = std::make_shared<coal::Box>(spec.size.x(), spec.size.y(), spec.size.z());
      return true;
    case CollisionGeometryType::Sphere:
      if (!positive(spec.radius))
      {
        err = "sphere radius must be positive finite";
        return false;
      }
      entry.geometry = std::make_shared<coal::Sphere>(spec.radius);
      return true;
    case CollisionGeometryType::Capsule:
      if (!positive(spec.radius) || !positive(spec.length))
      {
        err = "capsule radius and length must be positive finite";
        return false;
      }
      entry.geometry = std::make_shared<coal::Capsule>(spec.radius, spec.length);
      return true;
    case CollisionGeometryType::Cylinder:
      if (!positive(spec.radius) || !positive(spec.length))
      {
        err = "cylinder radius and length must be positive finite";
        return false;
      }
      entry.geometry = std::make_shared<coal::Cylinder>(spec.radius, spec.length);
      return true;
    case CollisionGeometryType::Mesh:
    {
      MeshGeometryData mesh;
      if (!loadMeshGeometry(spec.mesh_path, spec.mesh_scale, mesh, err))
      {
        return false;
      }

      auto geometry = std::make_shared<coal::BVHModel<coal::OBBRSS>>();
      const int begin_res =
          geometry->beginModel(static_cast<unsigned int>(mesh.triangles.size()),
                               static_cast<unsigned int>(mesh.vertices.size()));
      if (begin_res != coal::BVH_OK)
      {
        err = "failed to begin BVH model for mesh";
        return false;
      }
      const int add_res = geometry->addSubModel(mesh.vertices, mesh.triangles);
      if (add_res != coal::BVH_OK)
      {
        err = "failed to add triangles to BVH model";
        return false;
      }
      const int end_res = geometry->endModel();
      if (end_res != coal::BVH_OK)
      {
        err = "failed to finalize BVH model";
        return false;
      }
      geometry->computeLocalAABB();
      entry.geometry = geometry;
      entry.triangle_points = std::move(mesh.triangle_points);
      return true;
    }
  }

  err = "unsupported collision geometry type";
  return false;
}

}  // namespace

std::string normalizeMeshPath(const std::string& path)
{
  const std::filesystem::path fs_path(path);
  return std::filesystem::absolute(fs_path).lexically_normal().string();
}

std::string meshResourceUri(const std::string& mesh_path)
{
  return "file://" + normalizeMeshPath(mesh_path);
}

bool resolveMeshPath(const std::string& mesh_uri, std::string& mesh_path, std::string& err)
{
  std::filesystem::path resolved_path;
  if (mesh_uri.rfind("package://", 0) == 0)
  {
    const std::string remainder = mesh_uri.substr(std::char_traits<char>::length("package://"));
    const std::size_t slash = remainder.find('/');
    if (slash == std::string::npos)
    {
      err = "invalid package URI: " + mesh_uri;
      return false;
    }

    const std::string package_name = remainder.substr(0, slash);
    const std::string relative_path = remainder.substr(slash + 1);
    try
    {
      const std::string share_dir = ament_index_cpp::get_package_share_directory(package_name);
      resolved_path = std::filesystem::path(share_dir) / relative_path;
    }
    catch (const std::exception& ex)
    {
      err = std::string("failed to resolve package URI: ") + ex.what();
      return false;
    }
  }
  else
  {
    resolved_path = std::filesystem::path(mesh_uri);
  }

  const auto maybe_accept = [&](const std::filesystem::path& candidate) -> bool {
    if (!std::filesystem::exists(candidate))
    {
      return false;
    }
    const std::string ext = toLower(candidate.extension().string());
    if (ext != ".stl" && ext != ".dae")
    {
      return false;
    }
    mesh_path = candidate.string();
    return true;
  };

  if (maybe_accept(resolved_path))
  {
    err.clear();
    return true;
  }

  const std::string stem = resolved_path.stem().string();
  const std::array<std::filesystem::path, 8> candidates = {
      resolved_path.parent_path() / (stem + ".stl"),
      resolved_path.parent_path() / (stem + ".dae"),
      resolved_path.parent_path().parent_path() / "meshes" / (stem + ".stl"),
      resolved_path.parent_path().parent_path() / "meshes" / (stem + ".dae"),
      resolved_path.parent_path().parent_path() / "collision_dae" / (stem + ".dae"),
      resolved_path.parent_path().parent_path() / "collision_dae" / (stem + ".stl"),
      resolved_path.parent_path().parent_path() / "dae" / (stem + ".dae"),
      resolved_path.parent_path().parent_path() / "dae" / (stem + ".stl"),
  };

  for (const auto& candidate : candidates)
  {
    if (maybe_accept(candidate))
    {
      err.clear();
      return true;
    }
  }

  err = "failed to resolve mesh for URI: " + mesh_uri;
  return false;
}

bool fetchCollisionGeometry(const CollisionGeometrySpec& spec, std::shared_ptr<coal::CollisionGeometry>& geometry,
                            std::string& err)
{
  const std::string key = geometryCacheKey(spec);
  {
    std::scoped_lock<std::mutex> lock(g_geometry_cache_mutex);
    const auto it = g_geometry_cache.find(key);
    if (it != g_geometry_cache.end())
    {
      geometry = it->second.geometry;
      err.clear();
      return true;
    }
  }

  GeometryCacheEntry entry;
  if (!buildCollisionGeometry(spec, entry, err))
  {
    return false;
  }

  {
    std::scoped_lock<std::mutex> lock(g_geometry_cache_mutex);
    auto [it, cache_inserted] = g_geometry_cache.emplace(key, std::move(entry));
    (void)cache_inserted;
    geometry = it->second.geometry;
  }

  err.clear();
  return true;
}

bool fetchMeshTrianglePoints(const CollisionGeometrySpec& spec, std::vector<geometry_msgs::msg::Point>& points,
                             std::string& err)
{
  points.clear();
  if (spec.type != CollisionGeometryType::Mesh)
  {
    err.clear();
    return false;
  }

  const std::string key = geometryCacheKey(spec);
  {
    std::scoped_lock<std::mutex> lock(g_geometry_cache_mutex);
    const auto it = g_geometry_cache.find(key);
    if (it != g_geometry_cache.end())
    {
      points = it->second.triangle_points;
      err.clear();
      return true;
    }
  }

  GeometryCacheEntry entry;
  if (!buildCollisionGeometry(spec, entry, err))
  {
    return false;
  }

  {
    std::scoped_lock<std::mutex> lock(g_geometry_cache_mutex);
    auto [it, cache_inserted] = g_geometry_cache.emplace(key, std::move(entry));
    (void)cache_inserted;
    points = it->second.triangle_points;
  }

  err.clear();
  return true;
}

}  // namespace collision

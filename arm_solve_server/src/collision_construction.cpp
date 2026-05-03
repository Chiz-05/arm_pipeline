#include "arm_solve_server/arm_solve_server.hpp"
#include "math_util/math_util.hpp"
#include "arm_solve_server/assistant_tools.hpp"

#include <geometry_msgs/msg/point.hpp>
#include <iomanip>
#include <std_msgs/msg/color_rgba.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace arm_solve_server {

namespace {
constexpr char kCollisionFrameTopicPrefix[] = "/arm/collision_frames/frame_";
constexpr char kCollisionFrameMarkerNs[]    = "collision_frame";

std_msgs::msg::ColorRGBA makeColor(float r, float g, float b, float a) {
    std_msgs::msg::ColorRGBA color;
    color.r = r;
    color.g = g;
    color.b = b;
    color.a = a;
    return color;
}

geometry_msgs::msg::Point toPointMsg(const Eigen::Vector3d& point) {
    geometry_msgs::msg::Point msg;
    msg.x = point.x();
    msg.y = point.y();
    msg.z = point.z();
    return msg;
}

void appendCollisionPairMarkers(
    const collision::StateCollisionCheckResult& result, const std::string& frame_id,
    const rclcpp::Time& stamp, int& marker_id, visualization_msgs::msg::MarkerArray& markers) {
    for (const auto& pair : result.pairs) {
        visualization_msgs::msg::Marker point_marker;
        point_marker.header.frame_id    = frame_id;
        point_marker.header.stamp       = stamp;
        point_marker.ns                 = std::string(kCollisionFrameMarkerNs) + "/contacts";
        point_marker.id                 = marker_id++;
        point_marker.action             = visualization_msgs::msg::Marker::ADD;
        point_marker.type               = visualization_msgs::msg::Marker::SPHERE;
        point_marker.pose.position      = toPointMsg(pair.position);
        point_marker.pose.orientation.w = 1.0;
        point_marker.scale.x            = 0.018;
        point_marker.scale.y            = 0.018;
        point_marker.scale.z            = 0.018;
        point_marker.color              = makeColor(1.0F, 0.10F, 0.10F, 0.95F);
        markers.markers.push_back(std::move(point_marker));

        visualization_msgs::msg::Marker normal_marker;
        normal_marker.header.frame_id    = frame_id;
        normal_marker.header.stamp       = stamp;
        normal_marker.ns                 = std::string(kCollisionFrameMarkerNs) + "/normals";
        normal_marker.id                 = marker_id++;
        normal_marker.action             = visualization_msgs::msg::Marker::ADD;
        normal_marker.type               = visualization_msgs::msg::Marker::ARROW;
        normal_marker.pose.orientation.w = 1.0;
        normal_marker.scale.x            = 0.006;
        normal_marker.scale.y            = 0.012;
        normal_marker.scale.z            = 0.016;
        normal_marker.color              = makeColor(1.0F, 0.92F, 0.15F, 0.98F);
        normal_marker.points.push_back(toPointMsg(pair.position));
        const double normal_length = std::max(0.04, std::min(0.12, pair.penetration_depth + 0.04));
        normal_marker.points.push_back(toPointMsg(pair.position + pair.normal * normal_length));
        markers.markers.push_back(std::move(normal_marker));

        visualization_msgs::msg::Marker text_marker;
        text_marker.header.frame_id = frame_id;
        text_marker.header.stamp    = stamp;
        text_marker.ns              = std::string(kCollisionFrameMarkerNs) + "/labels";
        text_marker.id              = marker_id++;
        text_marker.action          = visualization_msgs::msg::Marker::ADD;
        text_marker.type            = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker.pose.position   = toPointMsg(pair.position + Eigen::Vector3d(0.0, 0.0, 0.03));
        text_marker.pose.orientation.w = 1.0;
        text_marker.scale.z            = 0.022;
        text_marker.color              = makeColor(1.0F, 0.96F, 0.72F, 0.98F);
        std::ostringstream oss;
        oss << pair.first_id << " <-> " << pair.second_id << " d=" << std::fixed
            << std::setprecision(4) << pair.penetration_depth;
        text_marker.text = oss.str();
        markers.markers.push_back(std::move(text_marker));
    }
}

void appendHudMarker(
    const std::string& label, const collision::StateCollisionCheckResult& result,
    const std::string& frame_id, const rclcpp::Time& stamp, int& marker_id,
    visualization_msgs::msg::MarkerArray& markers) {
    visualization_msgs::msg::Marker hud_marker;
    hud_marker.header.frame_id    = frame_id;
    hud_marker.header.stamp       = stamp;
    hud_marker.ns                 = std::string(kCollisionFrameMarkerNs) + "/hud";
    hud_marker.id                 = marker_id++;
    hud_marker.action             = visualization_msgs::msg::Marker::ADD;
    hud_marker.type               = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    hud_marker.pose.position      = toPointMsg(Eigen::Vector3d(0.0, 0.0, 1.0));
    hud_marker.pose.orientation.w = 1.0;
    hud_marker.scale.z            = 0.04;
    hud_marker.color              = makeColor(0.96F, 0.96F, 0.96F, 0.98F);
    hud_marker.text               = label + " | " + result.message;
    markers.markers.push_back(std::move(hud_marker));
}
std::string collisionFrameTopic(std::size_t frame_index) {
    std::ostringstream oss;
    oss << kCollisionFrameTopicPrefix << std::setw(3) << std::setfill('0') << frame_index;
    return oss.str();
}
} // namespace

void ArmSolveServer::clearCollisionFrameTopicsLocked() {
    const auto stamp = now();
    for (const auto& publisher : collision_frame_pubs_) {
        if (!publisher) {
            continue;
        }
        visualization_msgs::msg::MarkerArray markers;
        visualization_msgs::msg::Marker clear_marker;
        clear_marker.header.frame_id = "base_link";
        clear_marker.header.stamp    = stamp;
        clear_marker.ns              = kCollisionFrameMarkerNs;
        clear_marker.id              = 0;
        clear_marker.action          = visualization_msgs::msg::Marker::DELETEALL;
        markers.markers.push_back(std::move(clear_marker));
        publisher->publish(std::move(markers));
    }
}

rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    ArmSolveServer::ensureCollisionFramePublisherLocked(std::size_t frame_index) {
    if (collision_frame_pubs_.size() <= frame_index) {
        collision_frame_pubs_.resize(frame_index + 1);
    }
    auto& publisher = collision_frame_pubs_[frame_index];
    if (!publisher) {
        publisher = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            collisionFrameTopic(frame_index), rclcpp::QoS(1).transient_local());
    }
    return publisher;
}

bool ArmSolveServer::upsertExternalCollisionObject(
    collision::CollisionObjectSpec spec, std::string& err) {
    std::scoped_lock<std::mutex> lock(solve_executor_mutex_);
    if (!collision_checker_) {
        err = "collision checker is not available";
        return false;
    }
    if (!collision_checker_->upsertExternalObject(std::move(spec), err)) {
        return false;
    }
    publishCollisionMarkersLocked();
    return true;
}

bool ArmSolveServer::removeExternalCollisionObject(const std::string& id) {
    std::scoped_lock<std::mutex> lock(solve_executor_mutex_);
    if (!collision_checker_) {
        return false;
    }
    const bool removed = collision_checker_->removeExternalObject(id);
    if (removed) {
        publishCollisionMarkersLocked();
    }
    return removed;
}

void ArmSolveServer::clearExternalCollisionWorld() {
    std::scoped_lock<std::mutex> lock(solve_executor_mutex_);
    if (collision_checker_) {
        collision_checker_->clearExternalObjects();
        publishCollisionMarkersLocked();
    }
}

bool ArmSolveServer::setPlacementAreaPose(const types::Pose& pose, std::string& err) {
    std::scoped_lock<std::mutex> executor_lock(solve_executor_mutex_);
    if (!collision_checker_) {
        err = "collision checker is not available";
        return false;
    }
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.z)
        || !std::isfinite(pose.qx) || !std::isfinite(pose.qy) || !std::isfinite(pose.qz)
        || !std::isfinite(pose.qw)) {
        err = "placement area pose contains non-finite values";
        return false;
    }
    Eigen::Isometry3d placement_pose = math_util::poseToIsometry(pose);
    if (!collision_checker_->setPlacementAreaPose(placement_pose, err)) {
        return false;
    }
    publishCollisionMarkersLocked();
    return true;
}

void ArmSolveServer::publishCollisionMarkersLocked() {
    if (!collision_checker_ || !collision_markers_pub_) {
        return;
    }

    engineer_interfaces::msg::Joints current_joints_snapshot;
    {
        std::scoped_lock<std::mutex> lock(current_joints_mutex_);
        current_joints_snapshot = current_joints_;
    }

    types::JointState current_joint_state;
    current_joint_state.names.reserve(current_joints_snapshot.joints.size());
    current_joint_state.positions.reserve(current_joints_snapshot.joints.size());
    for (const auto& joint : current_joints_snapshot.joints) {
        current_joint_state.names.push_back(joint.name);
        current_joint_state.positions.push_back(joint.position);
    }

    std::vector<double> ordered_positions;
    std::string err;
    if (joint_state_to_ordered_positions(
            current_joint_state, planning_config_.joint_names, ordered_positions, err)) {
        collision_markers_pub_->publish(collision_checker_->makeFoxgloveMarkers(
            "base_link", now(), "collision", true, &ordered_positions));
        return;
    }

    collision_markers_pub_->publish(
        collision_checker_->makeFoxgloveMarkers("base_link", now(), "collision"));
}

void ArmSolveServer::clearCollisionMarkersLocked() {
    if (!collision_markers_pub_) {
        return;
    }

    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = "base_link";
    clear_marker.header.stamp    = now();
    clear_marker.ns              = "collision";
    clear_marker.id              = 0;
    clear_marker.action          = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(std::move(clear_marker));
    collision_markers_pub_->publish(std::move(markers));
}
} // namespace arm_solve_server

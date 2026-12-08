#pragma once
#include "geometry_msgs/msg/pose.hpp"
#include <cmath>

inline double wrapAngle(double a) {
    return std::atan2(std::sin(a), std::cos(a));
}

inline double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q) {
    double siny = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny, cosy);
}

inline void setPlanarYaw(geometry_msgs::msg::Pose& pose, double yaw) {
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = std::sin(yaw / 2.0);
    pose.orientation.w = std::cos(yaw / 2.0);
}

// Apply a displacement expressed in the robot frame to a planar pose.
inline void applyLocalDelta(geometry_msgs::msg::Pose& pose, const geometry_msgs::msg::Pose& delta) {
    double yaw = yawFromQuaternion(pose.orientation);
    pose.position.x += delta.position.x * std::cos(yaw) - delta.position.y * std::sin(yaw);
    pose.position.y += delta.position.x * std::sin(yaw) + delta.position.y * std::cos(yaw);
    setPlanarYaw(pose, yaw + yawFromQuaternion(delta.orientation));
}

// Planar pose (or transform) x, y, yaw
struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

// a * b: b expressed in the frame a
inline Pose2D compose(const Pose2D& a, const Pose2D& b) {
    double c = std::cos(a.yaw);
    double s = std::sin(a.yaw);
    return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, wrapAngle(a.yaw + b.yaw)};
}

inline Pose2D inverse(const Pose2D& a) {
    double c = std::cos(a.yaw);
    double s = std::sin(a.yaw);
    return {-(c * a.x + s * a.y), s * a.x - c * a.y, wrapAngle(-a.yaw)};
}

inline Pose2D toPose2D(const geometry_msgs::msg::Pose& pose) {
    return {pose.position.x, pose.position.y, yawFromQuaternion(pose.orientation)};
}

inline geometry_msgs::msg::Pose toPoseMsg(const Pose2D& pose) {
    geometry_msgs::msg::Pose msg;
    msg.position.x = pose.x;
    msg.position.y = pose.y;
    setPlanarYaw(msg, pose.yaw);
    return msg;
}

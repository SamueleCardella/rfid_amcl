#include "rfid_amcl/differential_motion_model.h"
#include "rfid_amcl/pose_utils.h"
#include <cmath>

bool DifferentialMotionModel::updateMotionModelOdometry(const std::shared_ptr<nav_msgs::msg::Odometry>& odom) {
    double newTime = odom->header.stamp.sec + odom->header.stamp.nanosec * 1e-9;
    double x = odom->pose.pose.position.x;
    double y = odom->pose.pose.position.y;
    double yaw = yawFromQuaternion(odom->pose.pose.orientation);

    if(!m_initialized) {
        // First message after a reset: only set the references
        m_currentTime = newTime;
        m_lastX = m_refX = x;
        m_lastY = m_refY = y;
        m_lastYaw = m_refYaw = yaw;
        m_initialized = true;
        m_belowSince = newTime;
        m_increment = OdomIncrement();
        m_appliedOdom = {x, y, yaw};
        return false;
    }
    double dt = newTime - m_currentTime;
    if(dt <= 0.0) {
        // Out of order or repeated message
        return false;
    }

    // Speed from consecutive odometry poses: the twist of the simulator is
    // noisier than its pose and would wake the filter up while stopped
    double linVel = std::hypot(x - m_lastX, y - m_lastY) / dt;
    double angVel = std::fabs(wrapAngle(yaw - m_lastYaw)) / dt;
    m_lastX = x;
    m_lastY = y;
    m_lastYaw = yaw;
    m_currentTime = newTime;

    if(linVel < m_stationaryLinVel && angVel < m_stationaryAngVel) {
        if(m_belowSince < 0.0) {
            m_belowSince = newTime;
        }
        if(newTime - m_belowSince >= m_stationaryTime) {
            m_stationary = true;
        }
    } else {
        m_belowSince = -1.0;
        m_stationary = false;
    }
    if(m_stationary) {
        // The reference pose is kept: any creep while stopped is applied
        // in one go when the robot moves again
        return false;
    }

    // Increment since the last applied pose, in the frame of that pose
    double dx = x - m_refX;
    double dy = y - m_refY;
    double c = std::cos(m_refYaw);
    double s = std::sin(m_refYaw);
    m_increment.dx = c * dx + s * dy;
    m_increment.dy = -s * dx + c * dy;
    m_increment.dyaw = wrapAngle(yaw - m_refYaw);
    m_travelledDistance += std::hypot(dx, dy);
    m_refX = x;
    m_refY = y;
    m_refYaw = yaw;
    m_appliedOdom = {x, y, yaw};
    return true;
}

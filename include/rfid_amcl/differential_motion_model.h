#pragma once 

#include "base_motion_model.h"

class DifferentialMotionModel : public BaseMotionModel {
private:
    // Odometry pose of the previous message, for the speed estimate
    double m_lastX = 0.0, m_lastY = 0.0, m_lastYaw = 0.0;
    // Odometry pose last applied to the particles
    double m_refX = 0.0, m_refY = 0.0, m_refYaw = 0.0;

public:
    bool updateMotionModelOdometry(const std::shared_ptr<nav_msgs::msg::Odometry>& odom) override;
};

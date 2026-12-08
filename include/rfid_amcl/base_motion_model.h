#pragma once 

#include "nav_msgs/msg/odometry.hpp"
#include "pose_utils.h"
#include <memory>

// Robot displacement since the last applied odometry pose, in the frame of
// that pose
struct OdomIncrement {
    double dx = 0.0;
    double dy = 0.0;
    double dyaw = 0.0;
};

class BaseMotionModel {
protected:
    OdomIncrement m_increment;
    Pose2D m_appliedOdom;               // odometry pose the particles were last moved to
    double m_currentTime = 0.0;
    double m_travelledDistance = 0.0;   // translation since the last reset [m]
    bool m_initialized = false;

    // Standstill detection: the robot is stopped when linear and angular speed
    // stay below the thresholds for m_stationaryTime seconds, and moves again
    // as soon as one of them is exceeded.
    double m_stationaryLinVel = 0.01;
    double m_stationaryAngVel = 0.02;
    double m_stationaryTime = 0.3;
    double m_belowSince = -1.0;
    bool m_stationary = true;

public:
    virtual ~BaseMotionModel() = default;

    const OdomIncrement& getIncrement() const {
        return m_increment;
    }

    const Pose2D& getAppliedOdomPose() const {
        return m_appliedOdom;
    }

    double getTravelledDistance() const {
        return m_travelledDistance;
    }

    bool isStationary() const {
        return m_stationary;
    }

    void setStationaryThresholds(double linVel, double angVel, double time) {
        m_stationaryLinVel = linVel;
        m_stationaryAngVel = angVel;
        m_stationaryTime = time;
    }

    // Forget the last odometry message: the next one only sets the reference,
    // so the first increment never mixes clocks or frames. The robot counts as
    // stopped until the first motion: leaving that state is immediate, while
    // entering it takes m_stationaryTime, during which still readings would
    // be accepted.
    void reset() {
        m_increment = OdomIncrement();
        m_travelledDistance = 0.0;
        m_initialized = false;
        m_belowSince = -1.0;
        m_stationary = true;
    }

    // Returns true when the particles must be moved by getIncrement()
    virtual bool updateMotionModelOdometry(const std::shared_ptr<nav_msgs::msg::Odometry>& odom) = 0;
};

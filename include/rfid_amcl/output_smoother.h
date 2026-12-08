#pragma once
#include "pose_utils.h"

struct OutputSmootherConfig {
    double maxCorrectionLin = 0.1;  // [m/s]
    double maxCorrectionAng = 0.1;  // [rad/s]
    double snapDistance = 0.5;      // [m]
    double snapMaxStd = 0.15;       // [m]
};

// Turns the filter estimate into a continuous map -> odom transform.
//
// The robot moves in the map with its odometry; the filter only corrects the
// map -> odom offset, and the correction is rate limited at the robot
// position: at most maxCorrectionLin [m/s] and maxCorrectionAng [rad/s], none
// while the robot is stopped. A large disagreement with a confident estimate
// (a real relocalization) is applied at once.
class OutputSmoother {
public:
    using Config = OutputSmootherConfig;

    explicit OutputSmoother(const Config& config = Config()) : m_config(config) {}

    // The next update takes the estimate as it is (after /initialpose)
    void reset() { m_valid = false; }

    bool isValid() const { return m_valid; }

    // estimate: filter pose in map; odomAtEstimate: odometry pose the
    // particles were last moved to; dt: time since the last update;
    // estimateStd: position standard deviation of the estimate.
    // Returns the map -> odom transform to publish.
    const Pose2D& update(const Pose2D& estimate, const Pose2D& odomAtEstimate,
                         double dt, bool stationary, double estimateStd);

    const Pose2D& mapToOdom() const { return m_mapToOdom; }

    unsigned int snaps() const { return m_snaps; }

private:
    Config m_config;
    Pose2D m_mapToOdom;
    bool m_valid = false;
    unsigned int m_snaps = 0;
};

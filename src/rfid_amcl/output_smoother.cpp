#include "rfid_amcl/output_smoother.h"
#include <algorithm>
#include <cmath>

const Pose2D& OutputSmoother::update(const Pose2D& estimate, const Pose2D& odomAtEstimate,
                                     double dt, bool stationary, double estimateStd) {
    Pose2D target = compose(estimate, inverse(odomAtEstimate));
    if(!m_valid) {
        m_mapToOdom = target;
        m_valid = true;
        return m_mapToOdom;
    }
    // Where the published transform puts the robot, and how far that is
    // from the estimate
    Pose2D published = compose(m_mapToOdom, odomAtEstimate);
    double dx = estimate.x - published.x;
    double dy = estimate.y - published.y;
    double dyaw = wrapAngle(estimate.yaw - published.yaw);
    double distance = std::hypot(dx, dy);

    if(distance > m_config.snapDistance && estimateStd < m_config.snapMaxStd) {
        m_mapToOdom = target;
        m_snaps++;
        return m_mapToOdom;
    }
    if(stationary || dt <= 0.0) {
        return m_mapToOdom;
    }
    double step = std::min(distance, m_config.maxCorrectionLin * dt);
    double maxTurn = m_config.maxCorrectionAng * dt;
    Pose2D corrected = published;
    if(distance > 0.0) {
        corrected.x += dx / distance * step;
        corrected.y += dy / distance * step;
    }
    corrected.yaw = wrapAngle(published.yaw + std::clamp(dyaw, -maxTurn, maxTurn));
    m_mapToOdom = compose(corrected, inverse(odomAtEstimate));
    return m_mapToOdom;
}

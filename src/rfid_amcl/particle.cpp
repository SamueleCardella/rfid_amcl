#include "rfid_amcl/particle.h"
#include <cmath>

void Particle::reset(double newX, double newY, double newYaw, size_t numTags) {
    x = newX;
    y = newY;
    yaw = wrapAngle(newYaw);
    logWeight = 0.0;
    tags.assign(numTags, TagPhaseState());
}

double Particle::distanceFromTag(const TagPosition& tag, const RfidTagsInfo& tagsInfo) const {
    double c = std::cos(yaw);
    double s = std::sin(yaw);
    double ax = x + c * tagsInfo.getAntennaX() - s * tagsInfo.getAntennaY();
    double ay = y + s * tagsInfo.getAntennaX() + c * tagsInfo.getAntennaY();
    double dx = ax - tag.x;
    double dy = ay - tag.y;
    double dz = tagsInfo.getAntennaZ() - tag.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double logBesselI0(double x) {
    // Abramowitz & Stegun 9.8.1 and 9.8.2, relative error below 2e-7
    x = std::fabs(x);
    if(x <= 3.75) {
        double t = (x / 3.75) * (x / 3.75);
        return std::log(1.0 + t * (3.5156229 + t * (3.0899424 + t * (1.2067492
                        + t * (0.2659732 + t * (0.0360768 + t * 0.0045813))))));
    }
    double t = 3.75 / x;
    double poly = 0.39894228 + t * (0.01328592 + t * (0.00225319 + t * (-0.00157565
                  + t * (0.00916281 + t * (-0.02057706 + t * (0.02635537
                  + t * (-0.01647633 + t * 0.00392377)))))));
    return x - 0.5 * std::log(x) + std::log(poly);
}

Particle::IntegrateResult Particle::integrate(const std::vector<TagReading>& readings,
                                              const RfidTagsInfo& tagsInfo,
                                              double arc,
                                              double kappa,
                                              double memoryLength) {
    const double phaseScale = 4.0 * M_PI / tagsInfo.getWavelength();
    IntegrateResult result;
    for(const auto& reading : readings) {
        TagPhaseState& state = tags[reading.index];
        double predicted = phaseScale * distanceFromTag(tagsInfo.getTag(reading.index), tagsInfo);
        std::complex<double> z = std::polar(1.0, reading.phase - predicted);
        if(state.W > 0.0 && memoryLength > 0.0) {
            double decay = std::exp(-(arc - state.lastArc) / memoryLength);
            state.S *= decay;
            state.W *= decay;
        }
        bool established = state.W >= kEstablishedSamples;
        double logBefore = logBesselI0(kappa * std::abs(state.S));
        state.S += z;
        state.W += 1.0;
        state.lastArc = arc;
        double delta = logBesselI0(kappa * std::abs(state.S)) - logBefore - kappa;
        result.deltaLog += delta;
        if(established) {
            result.informativeLog += delta;
            result.informative++;
        }
    }
    return result;
}

double Particle::tagC(size_t index) const {
    const TagPhaseState& state = tags[index];
    return state.W >= 2.0 ? std::abs(state.S) / state.W : 0.0;
}

double Particle::meanC() const {
    double total = 0.0;
    int count = 0;
    for(size_t i = 0; i < tags.size(); i++) {
        if(tags[i].W >= 2.0) {
            total += tagC(i);
            count++;
        }
    }
    return count > 0 ? total / count : 0.0;
}

geometry_msgs::msg::Pose Particle::getCurrentPose() const {
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    setPlanarYaw(pose, yaw);
    return pose;
}

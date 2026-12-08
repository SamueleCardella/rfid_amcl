#pragma once 
#include "geometry_msgs/msg/pose.hpp"
#include "rfid_tags_info.h"
#include "rfid_tag_phase.h"
#include "pose_utils.h"
#include <complex>
#include <vector>

// Phase history of one tag as seen from one particle.
//
// The index of Motroni et al. (eq. 14) does not depend on the reference
// sample, because a common phase rotation cancels in the modulus:
//     C = |sum_k exp(j (phi_meas_k - phi_pred_k))| / N
// so the history reduces to a running complex sum S and a sample count W.
// Both decay with the distance travelled, giving a sliding memory instead of
// fixed windows: a missed reading needs no reset.
struct TagPhaseState {
    std::complex<double> S{0.0, 0.0};
    double W = 0.0;
    double lastArc = 0.0;   // filter arc length at the last sample [m]
};

// log of the modified Bessel function of the first kind I0, stable for large x
double logBesselI0(double x);

class Particle {
public:
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    double logWeight = 0.0;
    std::vector<TagPhaseState> tags;

    Particle() = default;

    // New hypothesis with an empty phase history
    void reset(double x, double y, double yaw, size_t numTags);

    // Add the readings to the phase history and return the log-likelihood
    // increment of this particle. With von Mises phase noise of concentration
    // kappa and an unknown, uniformly distributed tag offset phi0, the
    // marginal likelihood of a history is proportional to I0(kappa |S|), so
    // each reading adds
    //     log I0(kappa |S_new|) - log I0(kappa |S_old|) - kappa
    // (shifted so that a perfectly coherent long history adds about 0).
    // The first reading of a tag adds the constant log I0(kappa) - kappa:
    // the same for every particle, but a particle injected without history
    // does not get it for free. Summed over a history the increments give
    // about kappa * W * (C - 1), the log of the window likelihood.
    struct IntegrateResult {
        double deltaLog = 0.0;          // increment over all readings
        double informativeLog = 0.0;    // increment over readings of tags
        int informative = 0;            // with an established history
    };
    IntegrateResult integrate(const std::vector<TagReading>& readings,
                              const RfidTagsInfo& tagsInfo,
                              double arc,
                              double kappa,
                              double memoryLength);

    // A tag history counts as established from this many (faded) samples
    static constexpr double kEstablishedSamples = 3.0;

    // Phase-coherence index C of one tag (0 if fewer than two samples)
    double tagC(size_t index) const;

    // Mean C over the tags with at least two samples (for display)
    double meanC() const;

    // 3D distance between the antenna phase centre and a tag
    double distanceFromTag(const TagPosition& tag, const RfidTagsInfo& tagsInfo) const;

    geometry_msgs::msg::Pose getCurrentPose() const;
};

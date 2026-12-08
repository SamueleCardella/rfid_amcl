#include "rfid_amcl/particle_filter.h"
#include "rfid_amcl/differential_motion_model.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace {

struct BinIndex {
    long long ix;
    long long iy;
    long long iyaw;
};

}  // namespace

ParticleFilter::ParticleFilter() {
    m_running = false;
    m_kappa = 1.0;
    m_kappaUsed = 1.0;
    m_covariance.fill(0.0);
    m_bestIndex = 0;
    m_clusters = 0;
    m_resamples = 0;
    m_lastResampleArc = 0.0;
    m_injected = 0;
    m_wSlow = 0.0;
    m_wFast = 0.0;
    m_estimate.orientation.w = 1.0;
    m_motionModel = std::make_unique<DifferentialMotionModel>();
}

void ParticleFilter::init(const ParticleFilterConfig& config, const RfidTagsInfo& tagsInfo) {
    m_config = config;
    m_config.minParticles = std::max(1, m_config.minParticles);
    m_config.maxParticles = std::max(m_config.minParticles, m_config.maxParticles);
    m_tagsInfo = tagsInfo;
    m_kappa = 1.0 / (m_config.phaseSigma * m_config.phaseSigma);
    m_gen.seed(m_config.randomSeed != 0 ? m_config.randomSeed : std::random_device{}());
    m_motionModel->setStationaryThresholds(m_config.stationaryLinVel,
                                           m_config.stationaryAngVel,
                                           m_config.stationaryTime);
}

void ParticleFilter::odomUpdate(const std::shared_ptr<nav_msgs::msg::Odometry>& odomUpdate) {
    if(!m_running) {
        return;
    }
    // Latest odometry, used as time reference for the RFID readings
    m_currentOdom = odomUpdate;
    if(!m_motionModel->updateMotionModelOdometry(odomUpdate)) {
        return; // First message, or robot stopped
    }
    moveParticles(m_motionModel->getIncrement());
}

void ParticleFilter::moveParticles(const OdomIncrement& increment) {
    double trans = std::hypot(increment.dx, increment.dy);
    double rot = std::fabs(increment.dyaw);
    double sigmaTrans = std::sqrt(m_config.alpha3 * trans + m_config.alpha4 * rot);
    double sigmaRot = std::sqrt(m_config.alpha1 * rot + m_config.alpha2 * trans);
    // Direction of the translation noise: along the motion, or the heading
    double ux = 1.0;
    double uy = 0.0;
    if(trans > 1e-9) {
        ux = increment.dx / trans;
        uy = increment.dy / trans;
    }
    std::normal_distribution<double> unit(0.0, 1.0);
    for(auto& p : m_particles) {
        double noiseTrans = sigmaTrans * unit(m_gen);
        double noiseRot = sigmaRot * unit(m_gen);
        double dx = increment.dx + noiseTrans * ux;
        double dy = increment.dy + noiseTrans * uy;
        // Half of the heading noise bends the displacement, as on an arc
        double cr = std::cos(noiseRot / 2.0);
        double sr = std::sin(noiseRot / 2.0);
        double ldx = cr * dx - sr * dy;
        double ldy = sr * dx + cr * dy;
        double c = std::cos(p.yaw);
        double s = std::sin(p.yaw);
        p.x += c * ldx - s * ldy;
        p.y += s * ldx + c * ldy;
        p.yaw = wrapAngle(p.yaw + increment.dyaw + noiseRot);
    }
}

void ParticleFilter::rfidUpdate(const std::shared_ptr<rfid_msgs::msg::TagArray>& measuredPhases) {
    if(!m_running || m_particles.empty() || !validPhase(*measuredPhases)) {
        return;
    }
    std::vector<TagReading> readings;
    readings.reserve(measuredPhases->tags.size());
    for(const auto& tag : measuredPhases->tags) {
        int index = m_tagsInfo.getTagIndex(tag.id);
        if(index >= 0) {
            readings.push_back({index, tag.phi});
        }
    }
    if(readings.empty()) {
        return;
    }

    std::vector<double> priorWeights;
    normalizedWeights(priorWeights);
    double arc = m_motionModel->getTravelledDistance();
    m_kappaUsed = m_config.adaptiveKappa ? effectiveKappa(priorWeights) : m_kappa;
    if(m_config.kappaWarmupDistance > 0.0) {
        m_kappaUsed *= std::min(1.0, arc / m_config.kappaWarmupDistance);
    }
    double maxLog = -std::numeric_limits<double>::infinity();
    std::vector<Particle::IntegrateResult> results(m_particles.size());
    for(size_t i = 0; i < m_particles.size(); i++) {
        Particle& p = m_particles[i];
        results[i] = p.integrate(readings, m_tagsInfo, arc, m_kappaUsed, m_config.memoryLength);
        p.logWeight += results[i].deltaLog;
        maxLog = std::max(maxLog, p.logWeight);
    }
    updateRecovery(priorWeights, results);
    // Only differences matter: keep the largest log-weight at 0
    for(auto& p : m_particles) {
        p.logWeight -= maxLog;
    }

    std::vector<double> weights;
    double neff = normalizedWeights(weights);
    if(neff < m_config.resampleNeffRatio * m_particles.size() &&
       arc - m_lastResampleArc >= m_config.resampleMinDistance) {
        resample(weights);
        m_lastResampleArc = arc;
    }
}

double ParticleFilter::effectiveKappa(const std::vector<double>& weights) const {
    // Weighted covariance of (x, y, lever * yaw): a heading error moves the
    // predicted trajectory by about lever * dyaw over the phase memory
    const double lever = 0.5 * m_config.memoryLength;
    double mx = 0.0, my = 0.0, ms = 0.0, mc = 0.0;
    for(size_t i = 0; i < m_particles.size(); i++) {
        mx += weights[i] * m_particles[i].x;
        my += weights[i] * m_particles[i].y;
        ms += weights[i] * std::sin(m_particles[i].yaw);
        mc += weights[i] * std::cos(m_particles[i].yaw);
    }
    double myaw = std::atan2(ms, mc);
    double c[3][3] = {{0.0}};
    for(size_t i = 0; i < m_particles.size(); i++) {
        double d[3] = {m_particles[i].x - mx, m_particles[i].y - my,
                       lever * wrapAngle(m_particles[i].yaw - myaw)};
        for(int r = 0; r < 3; r++) {
            for(int k = 0; k < 3; k++) {
                c[r][k] += weights[i] * d[r] * d[k];
            }
        }
    }
    double det = c[0][0] * (c[1][1] * c[2][2] - c[1][2] * c[2][1])
               - c[0][1] * (c[1][0] * c[2][2] - c[1][2] * c[2][0])
               + c[0][2] * (c[1][0] * c[2][1] - c[1][1] * c[2][0]);
    // Volume of the cloud per particle -> typical distance from the truth to
    // the nearest particle -> phase error that no particle can avoid
    double volume = std::pow(2.0 * M_PI, 1.5) * std::sqrt(std::max(0.0, det));
    double spacing = std::cbrt(volume / std::max<size_t>(1, m_particles.size()));
    double phaseError = 4.0 * M_PI / m_tagsInfo.getWavelength() * 0.5 * spacing;
    return 1.0 / (m_config.phaseSigma * m_config.phaseSigma + phaseError * phaseError);
}

void ParticleFilter::updateRecovery(const std::vector<double>& priorWeights,
                                    const std::vector<Particle::IntegrateResult>& results) {
    // Likelihood of one reading averaged over the cloud: close to 1 when the
    // particles explain the phases, lower when the filter is lost. Readings of
    // tags just come into view are left out: they cost the same to every
    // particle and would look like a drop.
    double meanLikelihood = 0.0;
    double totalWeight = 0.0;
    for(size_t i = 0; i < results.size(); i++) {
        if(results[i].informative > 0) {
            meanLikelihood += priorWeights[i] * std::exp(results[i].informativeLog / results[i].informative);
            totalWeight += priorWeights[i];
        }
    }
    if(totalWeight <= 0.0) {
        return;
    }
    meanLikelihood /= totalWeight;
    if(m_wSlow <= 0.0) {
        m_wSlow = meanLikelihood;
        m_wFast = meanLikelihood;
        return;
    }
    m_wSlow += m_config.recoveryAlphaSlow * (meanLikelihood - m_wSlow);
    m_wFast += m_config.recoveryAlphaFast * (meanLikelihood - m_wFast);
}

Particle ParticleFilter::randomParticleNearEstimate() {
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::normal_distribution<double> yawNoise(0.0, m_config.injectionYawSigma);
    double r = m_config.injectionRadius * std::sqrt(uniform(m_gen));
    double a = 2.0 * M_PI * uniform(m_gen);
    Particle p;
    p.reset(m_estimate.position.x + r * std::cos(a),
            m_estimate.position.y + r * std::sin(a),
            yawFromQuaternion(m_estimate.orientation) + yawNoise(m_gen),
            m_tagsInfo.size());
    return p;
}

double ParticleFilter::normalizedWeights(std::vector<double>& weights) const {
    weights.resize(m_particles.size());
    if(m_particles.empty()) {
        return 0.0;
    }
    double maxLog = -std::numeric_limits<double>::infinity();
    for(const auto& p : m_particles) {
        maxLog = std::max(maxLog, p.logWeight);
    }
    double total = 0.0;
    for(size_t i = 0; i < m_particles.size(); i++) {
        weights[i] = std::exp(m_particles[i].logWeight - maxLog);
        total += weights[i];
    }
    double sumSquares = 0.0;
    for(auto& w : weights) {
        w /= total;
        sumSquares += w * w;
    }
    return 1.0 / sumSquares;
}

long long ParticleFilter::binKey(double x, double y, double yaw) const {
    const long long offset = 1LL << 20;
    long long ix = static_cast<long long>(std::floor(x / m_config.binSizeXY)) + offset;
    long long iy = static_cast<long long>(std::floor(y / m_config.binSizeXY)) + offset;
    const long long yawBins = static_cast<long long>(std::ceil(2.0 * M_PI / m_config.binSizeYaw));
    long long iyaw = static_cast<long long>(std::floor((wrapAngle(yaw) + M_PI) / m_config.binSizeYaw)) % yawBins;
    return (ix << 42) | (iy << 21) | iyaw;
}

size_t ParticleFilter::kldParticleCount(size_t occupiedBins) const {
    if(occupiedBins <= 1) {
        return m_config.minParticles;
    }
    double k = static_cast<double>(occupiedBins - 1);
    double a = 2.0 / (9.0 * k);
    double b = 1.0 - a + std::sqrt(a) * m_config.kldZ;
    double n = std::ceil(k / (2.0 * m_config.kldErr) * b * b * b);
    return static_cast<size_t>(std::clamp(n, static_cast<double>(m_config.minParticles),
                                             static_cast<double>(m_config.maxParticles)));
}

void ParticleFilter::resample(const std::vector<double>& weights) {
    std::vector<double> cumulative(weights.size());
    std::partial_sum(weights.begin(), weights.end(), cumulative.begin());
    const double total = cumulative.back();
    const size_t last = cumulative.size() - 1;
    std::uniform_real_distribution<double> uniform(0.0, 1.0);

    // Systematic resampling: one random offset, n evenly spaced pointers
    auto systematic = [&](size_t n, auto&& take) {
        double step = total / n;
        double u = uniform(m_gen) * step;
        size_t i = 0;
        for(size_t m = 0; m < n; m++, u += step) {
            while(i < last && cumulative[i] < u) {
                i++;
            }
            take(i);
        }
    };

    // KLD-sampling: count the bins the resampled set would occupy, then draw
    // as many particles as needed to bound the approximation error
    std::unordered_set<long long> bins;
    systematic(m_config.maxParticles, [&](size_t i) {
        const Particle& p = m_particles[i];
        bins.insert(binKey(p.x, p.y, p.yaw));
    });
    size_t count = kldParticleCount(bins.size());

    // Recovery: part of the new set is drawn around the estimate when the
    // likelihood has dropped. The estimate is refreshed first so the disc is
    // centred on the current cloud.
    size_t injected = 0;
    if(m_wSlow > 0.0 && m_config.maxInjectionRatio > 0.0) {
        double ratio = std::clamp(1.0 - m_wFast / m_wSlow, 0.0, m_config.maxInjectionRatio);
        injected = static_cast<size_t>(std::round(ratio * count));
    }
    if(injected > 0) {
        computeEstimate();
    }

    std::vector<Particle> newParticles;
    newParticles.reserve(count);
    // Copies keep their phase history: good particles are never discarded
    systematic(count - injected, [&](size_t i) {
        newParticles.push_back(m_particles[i]);
        newParticles.back().logWeight = 0.0;
    });
    for(size_t k = 0; k < injected; k++) {
        newParticles.push_back(randomParticleNearEstimate());
    }
    if(injected > 0) {
        // Start the averages again so one drop does not inject forever
        m_wSlow = m_wFast;
        m_injected += injected;
    }
    m_particles.swap(newParticles);
    m_resamples++;
}

bool ParticleFilter::validPhase(const rfid_msgs::msg::TagArray& tagArray) const {
    // Readings taken while stopped carry no geometric information: skip them
    if(!m_currentOdom || m_motionModel->isStationary()) {
        return false;
    }
    double odomTime = m_currentOdom->header.stamp.sec + m_currentOdom->header.stamp.nanosec * 1e-9;
    double tagTime = tagArray.header.stamp.sec + tagArray.header.stamp.nanosec * 1e-9;
    return std::fabs(tagTime - odomTime) < m_config.rfidSyncTolerance;
}

void ParticleFilter::start(const geometry_msgs::msg::Pose& initialPose) {
    geometry_msgs::msg::PoseWithCovariance withCovariance;
    withCovariance.pose = initialPose;
    start(withCovariance);
}

void ParticleFilter::start(const geometry_msgs::msg::PoseWithCovariance& initialPose) {
    std::array<double, 36> cov{};
    if(m_config.useInitialPoseCovariance) {
        cov = initialPose.covariance;
    }
    double sigmaX = std::max(m_config.initSigmaXY, std::sqrt(std::max(0.0, cov[0])));
    double sigmaY = std::max(m_config.initSigmaXY, std::sqrt(std::max(0.0, cov[7])));
    double sigmaYaw = std::max(m_config.initSigmaYaw, std::sqrt(std::max(0.0, cov[35])));
    double yaw0 = yawFromQuaternion(initialPose.pose.orientation);
    std::normal_distribution<double> dx(0.0, sigmaX);
    std::normal_distribution<double> dy(0.0, sigmaY);
    std::normal_distribution<double> dyaw(0.0, sigmaYaw);
    m_particles.assign(m_config.maxParticles, Particle());
    for(auto& p : m_particles) {
        p.reset(initialPose.pose.position.x + dx(m_gen),
                initialPose.pose.position.y + dy(m_gen),
                yaw0 + dyaw(m_gen),
                m_tagsInfo.size());
    }
    m_motionModel->reset();
    m_currentOdom.reset();
    m_estimate = initialPose.pose;
    setPlanarYaw(m_estimate, yaw0);
    m_covariance.fill(0.0);
    m_covariance[0] = sigmaX * sigmaX;
    m_covariance[4] = sigmaY * sigmaY;
    m_covariance[8] = sigmaYaw * sigmaYaw;
    m_bestIndex = 0;
    m_resamples = 0;
    m_lastResampleArc = 0.0;
    m_injected = 0;
    m_wSlow = 0.0;
    m_wFast = 0.0;
    m_running = true;
}

void ParticleFilter::stop() {
    m_running = false;
}

geometry_msgs::msg::Pose ParticleFilter::getBestParticlePose() {
    if(m_running && !m_particles.empty()) {
        computeEstimate();
    }
    return m_estimate;
}

void ParticleFilter::computeEstimate() {
    std::vector<double> weights;
    normalizedWeights(weights);
    m_bestIndex = std::distance(weights.begin(), std::max_element(weights.begin(), weights.end()));

    // Histogram of the weighted particles
    const long long yawBins = static_cast<long long>(std::ceil(2.0 * M_PI / m_config.binSizeYaw));
    struct Bin {
        BinIndex index;
        double weight = 0.0;
        int cluster = -1;
    };
    std::unordered_map<long long, Bin> bins;
    std::vector<long long> particleBin(m_particles.size());
    for(size_t i = 0; i < m_particles.size(); i++) {
        const Particle& p = m_particles[i];
        long long key = binKey(p.x, p.y, p.yaw);
        particleBin[i] = key;
        Bin& bin = bins[key];
        bin.weight += weights[i];
        bin.index = {static_cast<long long>(std::floor(p.x / m_config.binSizeXY)),
                     static_cast<long long>(std::floor(p.y / m_config.binSizeXY)),
                     static_cast<long long>(std::floor((p.yaw + M_PI) / m_config.binSizeYaw)) % yawBins};
    }

    // Clusters: connected groups of occupied bins (26-neighbourhood, yaw wraps)
    const long long offset = 1LL << 20;
    auto keyOf = [&](long long ix, long long iy, long long iyaw) {
        return ((ix + offset) << 42) | ((iy + offset) << 21) | (((iyaw % yawBins) + yawBins) % yawBins);
    };
    std::vector<double> clusterWeight;
    std::vector<long long> stack;
    for(auto& entry : bins) {
        if(entry.second.cluster >= 0) {
            continue;
        }
        int id = static_cast<int>(clusterWeight.size());
        clusterWeight.push_back(0.0);
        entry.second.cluster = id;
        stack.push_back(entry.first);
        while(!stack.empty()) {
            Bin& bin = bins[stack.back()];
            stack.pop_back();
            clusterWeight[id] += bin.weight;
            for(long long ix = -1; ix <= 1; ix++) {
                for(long long iy = -1; iy <= 1; iy++) {
                    for(long long iyaw = -1; iyaw <= 1; iyaw++) {
                        auto it = bins.find(keyOf(bin.index.ix + ix, bin.index.iy + iy, bin.index.iyaw + iyaw));
                        if(it != bins.end() && it->second.cluster < 0) {
                            it->second.cluster = id;
                            stack.push_back(it->first);
                        }
                    }
                }
            }
        }
    }
    m_clusters = clusterWeight.size();
    int best = static_cast<int>(std::distance(clusterWeight.begin(),
                                std::max_element(clusterWeight.begin(), clusterWeight.end())));

    // Weighted mean and covariance of the heaviest cluster
    double total = 0.0, mx = 0.0, my = 0.0, ms = 0.0, mc = 0.0;
    for(size_t i = 0; i < m_particles.size(); i++) {
        if(bins[particleBin[i]].cluster != best) {
            continue;
        }
        const Particle& p = m_particles[i];
        total += weights[i];
        mx += weights[i] * p.x;
        my += weights[i] * p.y;
        ms += weights[i] * std::sin(p.yaw);
        mc += weights[i] * std::cos(p.yaw);
    }
    if(total <= 0.0) {
        return;
    }
    mx /= total;
    my /= total;
    double myaw = std::atan2(ms, mc);
    std::array<double, 9> cov{};
    for(size_t i = 0; i < m_particles.size(); i++) {
        if(bins[particleBin[i]].cluster != best) {
            continue;
        }
        const Particle& p = m_particles[i];
        double w = weights[i] / total;
        double d[3] = {p.x - mx, p.y - my, wrapAngle(p.yaw - myaw)};
        for(int r = 0; r < 3; r++) {
            for(int c = 0; c < 3; c++) {
                cov[r * 3 + c] += w * d[r] * d[c];
            }
        }
    }
    m_covariance = cov;
    m_estimate.position.x = mx;
    m_estimate.position.y = my;
    m_estimate.position.z = 0.0;
    setPlanarYaw(m_estimate, myaw);
}

ParticleFilterStats ParticleFilter::getStats() const {
    ParticleFilterStats stats;
    stats.particles = m_particles.size();
    std::vector<double> weights;
    stats.neff = normalizedWeights(weights);
    if(m_bestIndex < m_particles.size()) {
        stats.bestC = m_particles[m_bestIndex].meanC();
    }
    stats.kappa = m_kappaUsed;
    stats.clusters = m_clusters;
    stats.resamples = m_resamples;
    stats.injected = m_injected;
    stats.wSlow = m_wSlow;
    stats.wFast = m_wFast;
    stats.stationary = m_motionModel->isStationary();
    return stats;
}

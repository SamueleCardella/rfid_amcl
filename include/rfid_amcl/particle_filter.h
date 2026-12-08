#pragma once

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_with_covariance.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rfid_msgs/msg/tag_array.hpp"
#include "base_motion_model.h"
#include "rfid_tags_info.h"
#include "particle.h"
#include <array>
#include <memory>
#include <random>
#include <vector>

struct ParticleFilterConfig {
    // Particle count, adapted by KLD-sampling at every resampling
    int minParticles = 300;
    int maxParticles = 3000;

    // Initial cloud around /initialpose: the standard deviations of its
    // covariance (if useInitialPoseCovariance), but never less than these
    double initSigmaXY = 0.05;      // [m]
    double initSigmaYaw = 0.05;     // [rad]
    bool useInitialPoseCovariance = true;

    // Measurement model
    double phaseSigma = 0.3;        // effective phase noise [rad], kappa = 1/sigma^2
    // Add to phaseSigma the phase error due to the spacing of the particles,
    // so the weights stay soft while the cloud is wide (no early collapse on
    // a wrong phase mode) and reach 1/phaseSigma^2 once it has converged
    bool adaptiveKappa = true;
    // Over the first metres after start() the concentration grows linearly
    // from 0 to its value: the first resamplings, decided on a short phase
    // history, cannot lock the cloud on a wrong phase cycle (0 disables)
    double kappaWarmupDistance = 2.0;   // [m]
    double memoryLength = 2.0;      // phase history fades over this distance [m]
    double rfidSyncTolerance = 0.05;// max time between a reading and the last odometry [s]

    // Process noise, variance per unit of motion so it does not depend on
    // the odometry rate:
    //   rotation    var = alpha1 * |dyaw| + alpha2 * |dtrans|   [rad^2]
    //   translation var = alpha3 * |dtrans| + alpha4 * |dyaw|   [m^2]
    double alpha1 = 1e-3;
    double alpha2 = 1e-4;
    double alpha3 = 2e-4;
    double alpha4 = 1e-5;

    // Resampling when the effective sample size drops below this fraction,
    // and the robot travelled at least resampleMinDistance since the last one
    double resampleNeffRatio = 0.5;
    double resampleMinDistance = 0.0;   // [m]
    // KLD-sampling: bound on the KL error, upper standard normal quantile
    // (2.33 = 99%) and histogram bins
    double kldErr = 0.05;
    double kldZ = 2.33;
    double binSizeXY = 0.1;         // [m]
    double binSizeYaw = 0.1745;     // [rad], 10 degrees

    // Recovery (augmented MCL): two moving averages of the measurement
    // likelihood; when the fast one drops below the slow one, a fraction
    // 1 - fast/slow of the resampled particles (at most maxInjectionRatio) is
    // drawn uniformly in a disc around the estimate
    double recoveryAlphaSlow = 0.001;
    double recoveryAlphaFast = 0.1;
    double maxInjectionRatio = 0.0;     // off: see the parameter file
    double injectionRadius = 1.5;   // [m]
    double injectionYawSigma = 0.2; // [rad]

    unsigned int randomSeed = 0;    // 0 draws a random seed

    double stationaryLinVel = 0.01; // [m/s]
    double stationaryAngVel = 0.02; // [rad/s]
    double stationaryTime = 0.3;    // [s]
};

struct ParticleFilterStats {
    size_t particles = 0;
    double neff = 0.0;
    double bestC = 0.0;             // mean C of the heaviest particle
    double kappa = 0.0;             // concentration used at the last update
    size_t clusters = 0;
    size_t resamples = 0;
    size_t injected = 0;            // particles injected since start
    double wSlow = 0.0;
    double wFast = 0.0;
    bool stationary = true;
};

class ParticleFilter {
private:
    ParticleFilterConfig m_config;
    RfidTagsInfo m_tagsInfo;
    bool m_running;
    std::vector<Particle> m_particles;
    std::shared_ptr<nav_msgs::msg::Odometry> m_currentOdom;
    std::unique_ptr<BaseMotionModel> m_motionModel;
    std::mt19937 m_gen;
    double m_kappa;                 // 1/phaseSigma^2
    double m_kappaUsed;             // after the resolution correction

    geometry_msgs::msg::Pose m_estimate;
    std::array<double, 9> m_covariance;    // x, y, yaw row-major
    size_t m_bestIndex;
    size_t m_clusters;
    size_t m_resamples;
    double m_lastResampleArc;
    size_t m_injected;
    double m_wSlow;
    double m_wFast;

    void moveParticles(const OdomIncrement& increment);

    // Normalized weights from the log-weights; returns the effective sample size
    double normalizedWeights(std::vector<double>& weights) const;

    void resample(const std::vector<double>& weights);

    // Update the moving averages with the mean likelihood of one reading of
    // a tag with an established history
    void updateRecovery(const std::vector<double>& priorWeights,
                        const std::vector<Particle::IntegrateResult>& results);

    Particle randomParticleNearEstimate();

    // KLD-sampling bound for k occupied bins
    size_t kldParticleCount(size_t occupiedBins) const;

    long long binKey(double x, double y, double yaw) const;

    bool validPhase(const rfid_msgs::msg::TagArray& tagArray) const;

    void computeEstimate();

    // Concentration for the next update, given the spread of the cloud
    double effectiveKappa(const std::vector<double>& weights) const;

public:

    ParticleFilter();

    void init(const ParticleFilterConfig& config, const RfidTagsInfo& tagsInfo);

    void odomUpdate(const std::shared_ptr<nav_msgs::msg::Odometry>& odomUpdate);

    void rfidUpdate(const std::shared_ptr<rfid_msgs::msg::TagArray>& measuredPhases);

    // Spread the particles with the standard deviations of the covariance
    // (x, y, yaw), bounded below by the configured initial sigmas
    void start(const geometry_msgs::msg::PoseWithCovariance& initialPose);

    // Same, with the configured initial sigmas only
    void start(const geometry_msgs::msg::Pose& initialPose);

    void stop();

    bool isRunning() const { return m_running; }

    bool isStationary() const { return m_motionModel->isStationary(); }

    // Last odometry message received since start(), null before the first
    std::shared_ptr<const nav_msgs::msg::Odometry> getLastOdom() const { return m_currentOdom; }

    // Odometry pose the particles (and so the estimate) were last moved to
    const Pose2D& getOdomAtEstimate() const { return m_motionModel->getAppliedOdomPose(); }

    // Weighted mean of the heaviest cluster of particles
    geometry_msgs::msg::Pose getBestParticlePose();

    // Covariance of the estimate over x, y, yaw (row-major 3x3)
    const std::array<double, 9>& getCovariance() const { return m_covariance; }

    const std::vector<Particle>& getParticles() const { return m_particles; }

    size_t getBestParticleIndex() const { return m_bestIndex; }

    ParticleFilterStats getStats() const;
};

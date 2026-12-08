#include <gtest/gtest.h>

#include <cmath>
#include <complex>
#include <memory>
#include <random>
#include <vector>

#include "rfid_amcl/particle.h"
#include "rfid_amcl/particle_filter.h"
#include "rfid_amcl/output_smoother.h"

namespace {

constexpr double kLambda = 0.34;
constexpr double kPhi0 = 0.1;
constexpr double kKappa = 1.0 / (0.3 * 0.3);

RfidTagsInfo makeTags(const std::vector<std::array<double, 3>>& positions) {
    RfidTagsInfo info;
    info.setPhaseModel(kLambda, 0.0, 0.0, 0.0);
    for(size_t i = 0; i < positions.size(); i++) {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = positions[i][0];
        pose.pose.position.y = positions[i][1];
        pose.pose.position.z = positions[i][2];
        info.addTagInfo("T" + std::to_string(i), pose);
    }
    return info;
}

// Phase as produced by the Gazebo plugin: 4*pi*d/lambda + phi0, modulo 2*pi
double measuredPhase(const TagPosition& tag, double x, double y, double noise = 0.0) {
    double d = std::sqrt(std::pow(x - tag.x, 2) + std::pow(y - tag.y, 2) + std::pow(tag.z, 2));
    double phase = std::fmod(4.0 * M_PI * d / kLambda + kPhi0 + noise, 2.0 * M_PI);
    return phase < 0.0 ? phase + 2.0 * M_PI : phase;
}

std::shared_ptr<nav_msgs::msg::Odometry> odomAt(double t, double x, double y, double yaw) {
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->header.stamp.sec = static_cast<int32_t>(std::floor(t));
    odom->header.stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
    odom->pose.pose.position.x = x;
    odom->pose.pose.position.y = y;
    setPlanarYaw(odom->pose.pose, yaw);
    return odom;
}

std::shared_ptr<rfid_msgs::msg::TagArray> tagsAt(double t, const RfidTagsInfo& info,
                                                 double x, double y) {
    auto msg = std::make_shared<rfid_msgs::msg::TagArray>();
    msg->header.stamp.sec = static_cast<int32_t>(std::floor(t));
    msg->header.stamp.nanosec = static_cast<uint32_t>((t - std::floor(t)) * 1e9);
    for(size_t i = 0; i < info.size(); i++) {
        rfid_msgs::msg::Tag tag;
        tag.id = info.getTag(static_cast<int>(i)).id;
        tag.phi = measuredPhase(info.getTag(static_cast<int>(i)), x, y);
        msg->tags.push_back(tag);
    }
    msg->n_tags = msg->tags.size();
    return msg;
}

// The true robot runs along the x axis; the particle runs on a parallel line
// shifted by (offsetX, offsetY). Phases are measured with measureInfo (the
// world) and predicted with modelInfo (what the filter believes).
double runStraightLine(Particle& particle, const RfidTagsInfo& modelInfo, double offsetX,
                       double offsetY, double length = 2.0,
                       const RfidTagsInfo* measureInfo = nullptr) {
    const RfidTagsInfo& world = measureInfo ? *measureInfo : modelInfo;
    double total = 0.0;
    for(double s = 0.0; s <= length + 1e-9; s += 0.05) {
        particle.x = s + offsetX;
        particle.y = offsetY;
        std::vector<TagReading> readings;
        for(size_t i = 0; i < world.size(); i++) {
            readings.push_back({static_cast<int>(i), measuredPhase(world.getTag(static_cast<int>(i)), s, 0.0)});
        }
        total += particle.integrate(readings, modelInfo, s, kKappa, 0.0).deltaLog;
    }
    return total;
}

}  // namespace

TEST(Particle, TruePoseIsCoherent) {
    RfidTagsInfo info = makeTags({{{1.0, 1.0, 1.158}}});
    Particle p;
    p.reset(0.0, 0.0, 0.0, info.size());
    double logLik = runStraightLine(p, info, 0.0, 0.0);
    EXPECT_NEAR(p.tagC(0), 1.0, 1e-9);
    // The increments telescope to log I0(kappa N) - N kappa
    double n = p.tags[0].W;
    EXPECT_NEAR(logLik, logBesselI0(kKappa * n) - n * kKappa, 1e-6);
}

TEST(Particle, LogBesselI0) {
    EXPECT_NEAR(logBesselI0(0.0), 0.0, 1e-7);
    EXPECT_NEAR(logBesselI0(1.0), std::log(std::cyl_bessel_i(0.0, 1.0)), 1e-6);
    EXPECT_NEAR(logBesselI0(3.75), std::log(std::cyl_bessel_i(0.0, 3.75)), 1e-6);
    EXPECT_NEAR(logBesselI0(11.1), std::log(std::cyl_bessel_i(0.0, 11.1)), 1e-6);
    EXPECT_NEAR(logBesselI0(300.0), std::log(std::cyl_bessel_i(0.0, 300.0)), 1e-6);
    // Large arguments do not overflow
    EXPECT_TRUE(std::isfinite(logBesselI0(1e5)));
}

TEST(Particle, AlongTrackOffsetIsLessCoherent) {
    RfidTagsInfo info = makeTags({{{1.0, 1.0, 1.158}}});
    Particle good;
    good.reset(0.0, 0.0, 0.0, info.size());
    Particle bad;
    bad.reset(0.1, 0.0, 0.0, info.size());
    double logGood = runStraightLine(good, info, 0.0, 0.0);
    double logBad = runStraightLine(bad, info, 0.1, 0.0);
    EXPECT_LT(bad.tagC(0), good.tagC(0) - 0.1);
    EXPECT_LT(logBad, logGood - 10.0);
}

TEST(Particle, LateralOffsetIsSeparatedByTheWeight) {
    // With one tag a 10 cm lateral offset leaves C close to 1, but the
    // weight, exponential in W * (C - 1), still tells the two apart
    RfidTagsInfo info = makeTags({{{1.0, 1.0, 1.158}}});
    Particle good;
    good.reset(0.0, 0.0, 0.0, info.size());
    Particle bad;
    bad.reset(0.0, 0.1, 0.0, info.size());
    double logGood = runStraightLine(good, info, 0.0, 0.0);
    double logBad = runStraightLine(bad, info, 0.0, 0.1);
    EXPECT_GT(bad.tagC(0), 0.98);
    EXPECT_LT(logBad, logGood - 2.0);
}

TEST(Particle, Model3DMatchesSimulatorBetterThan2D) {
    // The simulator measures 3D distances to a tag at 1.158 m: a particle at
    // the true pose is fully coherent only if the model uses the tag height
    RfidTagsInfo world = makeTags({{{1.0, 0.8, 1.158}}});
    RfidTagsInfo model2D = makeTags({{{1.0, 0.8, 0.0}}});
    Particle with3D;
    with3D.reset(0.0, 0.0, 0.0, world.size());
    Particle with2D;
    with2D.reset(0.0, 0.0, 0.0, world.size());
    runStraightLine(with3D, world, 0.0, 0.0, 3.0);
    runStraightLine(with2D, model2D, 0.0, 0.0, 3.0, &world);
    EXPECT_GT(with3D.tagC(0), 0.999);
    EXPECT_LT(with2D.tagC(0), 0.9);
}

TEST(Particle, IndexDoesNotDependOnReferenceSample) {
    // Paper eq. 14 with the first sample as reference equals |S| / N
    std::mt19937 gen(3);
    std::uniform_real_distribution<double> u(-M_PI, M_PI);
    std::vector<double> meas, pred;
    for(int k = 0; k < 30; k++) {
        meas.push_back(u(gen));
        pred.push_back(u(gen));
    }
    std::complex<double> paper(0.0, 0.0);
    for(size_t k = 0; k < meas.size(); k++) {
        std::complex<double> b = std::polar(1.0, -(meas[k] - meas[0]));
        std::complex<double> a = std::polar(1.0, -(pred[k] - pred[0]));
        paper += std::conj(b) * a;
    }
    std::complex<double> sum(0.0, 0.0);
    for(size_t k = 0; k < meas.size(); k++) {
        sum += std::polar(1.0, meas[k] - pred[k]);
    }
    EXPECT_NEAR(std::abs(paper) / meas.size(), std::abs(sum) / meas.size(), 1e-12);
}

TEST(Particle, FirstReadingCostsTheSameToEveryParticle) {
    RfidTagsInfo info = makeTags({{{1.0, 1.0, 1.158}}, {{3.0, -1.0, 1.158}}});
    std::vector<TagReading> readings = {{0, 1.2}, {1, 4.0}};
    Particle a;
    a.reset(0.7, -0.3, 0.4, info.size());
    Particle b;
    b.reset(-2.0, 1.5, -1.0, info.size());
    double expected = 2.0 * (logBesselI0(kKappa) - kKappa);
    EXPECT_NEAR(a.integrate(readings, info, 0.0, kKappa, 2.0).deltaLog, expected, 1e-9);
    EXPECT_NEAR(b.integrate(readings, info, 0.0, kKappa, 2.0).deltaLog, expected, 1e-9);
    EXPECT_LT(expected, -1.0);
}

TEST(Particle, ManyTagsInOneMessageEqualSeparateMessages) {
    // Regression for the old bug: C was summed once per tag in the message
    RfidTagsInfo info = makeTags({{{1.0, 1.0, 1.158}}, {{2.5, -1.0, 1.158}}, {{0.5, 2.0, 0.9}}});
    Particle together;
    together.reset(0.0, 0.05, 0.0, info.size());
    Particle separate;
    separate.reset(0.0, 0.05, 0.0, info.size());
    double logTogether = 0.0, logSeparate = 0.0;
    for(double s = 0.0; s <= 2.0; s += 0.05) {
        together.x = separate.x = s;
        std::vector<TagReading> all;
        for(size_t i = 0; i < info.size(); i++) {
            all.push_back({static_cast<int>(i), measuredPhase(info.getTag(static_cast<int>(i)), s, 0.0)});
        }
        logTogether += together.integrate(all, info, s, kKappa, 2.0).deltaLog;
        for(const auto& reading : all) {
            logSeparate += separate.integrate({reading}, info, s, kKappa, 2.0).deltaLog;
        }
    }
    EXPECT_NEAR(logTogether, logSeparate, 1e-9);
    for(size_t i = 0; i < info.size(); i++) {
        EXPECT_NEAR(together.tagC(i), separate.tagC(i), 1e-12);
    }
}

TEST(Particle, HistoryFadesWithDistance) {
    RfidTagsInfo info = makeTags({{{1.0, 1.0, 1.158}}});
    Particle p;
    p.reset(0.0, 0.0, 0.0, info.size());
    p.integrate({{0, 1.0}}, info, 0.0, kKappa, 1.0);
    p.integrate({{0, 1.0}}, info, 0.0, kKappa, 1.0);
    EXPECT_NEAR(p.tags[0].W, 2.0, 1e-12);
    // After 5 memory lengths the old samples weigh e^-5 each
    p.integrate({{0, 1.0}}, info, 5.0, kKappa, 1.0);
    EXPECT_NEAR(p.tags[0].W, 1.0 + 2.0 * std::exp(-5.0), 1e-12);
}

class FilterTest : public ::testing::Test {
protected:
    RfidTagsInfo info = makeTags({{{1.0, 1.0, 1.158}}, {{2.5, -1.0, 1.158}}, {{4.0, 1.2, 1.158}}});
    ParticleFilterConfig config;

    void SetUp() override {
        config.randomSeed = 7;
        config.minParticles = 100;
        config.maxParticles = 1000;
        config.initSigmaXY = 0.1;
        config.initSigmaYaw = 0.05;
        config.kappaWarmupDistance = 0.0;
    }

    geometry_msgs::msg::Pose startPose() {
        geometry_msgs::msg::Pose pose;
        setPlanarYaw(pose, 0.0);
        return pose;
    }

    // Drive along x at 0.4 m/s with odometry at 50 Hz and readings at 10 Hz
    void drive(ParticleFilter& filter, double t0, double x0, double length,
               bool withTags = true, double* tEnd = nullptr) {
        double t = t0;
        double x = x0;
        int step = 0;
        while(x < x0 + length) {
            t += 0.02;
            x += 0.4 * 0.02;
            filter.odomUpdate(odomAt(t, x, 0.0, 0.0));
            if(withTags && ++step % 5 == 0) {
                filter.rfidUpdate(tagsAt(t, info, x, 0.0));
            }
        }
        if(tEnd) {
            *tEnd = t;
        }
    }
};

TEST_F(FilterTest, ConvergesFromSmallError) {
    ParticleFilter filter;
    filter.init(config, info);
    auto pose = startPose();
    pose.position.y = 0.08;  // 8 cm lateral error
    filter.start(pose);
    filter.odomUpdate(odomAt(0.0, 0.0, 0.0, 0.0));
    drive(filter, 0.0, 0.0, 4.0);
    auto estimate = filter.getBestParticlePose();
    EXPECT_NEAR(estimate.position.y, 0.0, 0.03);
    EXPECT_NEAR(estimate.position.x, 4.0, 0.05);
    EXPECT_GT(filter.getStats().resamples, 0u);
    // KLD-sampling shrinks the set once the cloud is concentrated
    EXPECT_LT(filter.getStats().particles, static_cast<size_t>(config.maxParticles));
}

TEST_F(FilterTest, NoInformationKeepsTheCloud) {
    // Readings of unknown tags only: no resampling, the cloud keeps its spread
    ParticleFilter filter;
    filter.init(config, info);
    filter.start(startPose());
    filter.odomUpdate(odomAt(0.0, 0.0, 0.0, 0.0));
    double t = 0.0;
    for(double x = 0.008; x < 2.0; x += 0.008) {
        t += 0.02;
        filter.odomUpdate(odomAt(t, x, 0.0, 0.0));
        auto msg = std::make_shared<rfid_msgs::msg::TagArray>();
        msg->header.stamp = odomAt(t, 0, 0, 0)->header.stamp;
        rfid_msgs::msg::Tag unknown;
        unknown.id = "not-a-reference-tag";
        unknown.phi = 1.0;
        msg->tags.push_back(unknown);
        filter.rfidUpdate(msg);
    }
    EXPECT_EQ(filter.getStats().resamples, 0u);
    EXPECT_EQ(filter.getStats().particles, static_cast<size_t>(config.maxParticles));
    double mean = 0.0, var = 0.0;
    for(const auto& p : filter.getParticles()) {
        mean += p.y;
    }
    mean /= filter.getParticles().size();
    for(const auto& p : filter.getParticles()) {
        var += (p.y - mean) * (p.y - mean);
    }
    EXPECT_GT(std::sqrt(var / filter.getParticles().size()), 0.08);
}

TEST_F(FilterTest, IgnoresReadingsWhileStopped) {
    ParticleFilter filter;
    filter.init(config, info);
    filter.start(startPose());
    filter.odomUpdate(odomAt(0.0, 0.0, 0.0, 0.0));
    double t = 0.0;
    drive(filter, 0.0, 0.0, 1.0, true, &t);
    double xStop = 0.0;
    for(double x = 0.0; x < 1.0; x += 0.4 * 0.02) {
        xStop = x + 0.4 * 0.02;
    }
    // Stand still: odometry pose constant, readings keep coming
    auto standStill = [&](int steps) {
        for(int k = 0; k < steps; k++) {
            t += 0.02;
            filter.odomUpdate(odomAt(t, xStop, 0.0, 0.0));
            if(k % 5 == 0) {
                filter.rfidUpdate(tagsAt(t, info, xStop, 0.0));
            }
        }
    };
    standStill(50);
    ASSERT_TRUE(filter.isStationary());
    size_t resamples = filter.getStats().resamples;
    auto before = filter.getBestParticlePose();
    standStill(100);
    EXPECT_TRUE(filter.isStationary());
    EXPECT_EQ(filter.getStats().resamples, resamples);
    auto after = filter.getBestParticlePose();
    EXPECT_DOUBLE_EQ(after.position.x, before.position.x);
    EXPECT_DOUBLE_EQ(after.position.y, before.position.y);
}

TEST(OutputSmoother, FirstUpdateTakesTheEstimate) {
    OutputSmoother smoother;
    Pose2D estimate{1.0, 2.0, 0.3};
    Pose2D odom{0.5, -0.2, 0.1};
    Pose2D mapToOdom = smoother.update(estimate, odom, 0.0, false, 1.0);
    Pose2D robot = compose(mapToOdom, odom);
    EXPECT_NEAR(robot.x, 1.0, 1e-12);
    EXPECT_NEAR(robot.y, 2.0, 1e-12);
    EXPECT_NEAR(robot.yaw, 0.3, 1e-12);
}

TEST(OutputSmoother, CorrectionIsRateLimitedAtTheRobot) {
    OutputSmoother smoother;
    // Robot far from the odom origin: a yaw correction must not swing it
    Pose2D odom{10.0, 0.0, 0.0};
    smoother.update({10.0, 0.0, 0.0}, odom, 0.0, false, 0.01);
    Pose2D mapToOdom = smoother.update({10.3, 0.0, 0.05}, odom, 0.1, false, 0.01);
    Pose2D robot = compose(mapToOdom, odom);
    EXPECT_NEAR(robot.x, 10.01, 1e-9);   // 0.1 m/s for 0.1 s
    EXPECT_NEAR(robot.y, 0.0, 1e-9);
    EXPECT_NEAR(robot.yaw, 0.01, 1e-9);  // 0.1 rad/s for 0.1 s
}

TEST(OutputSmoother, NoCorrectionWhileStopped) {
    OutputSmoother smoother;
    Pose2D odom{1.0, 1.0, 0.0};
    Pose2D first = smoother.update({1.0, 1.0, 0.0}, odom, 0.0, false, 0.01);
    Pose2D second = smoother.update({1.2, 1.1, 0.05}, odom, 0.1, true, 0.01);
    EXPECT_DOUBLE_EQ(first.x, second.x);
    EXPECT_DOUBLE_EQ(first.y, second.y);
    EXPECT_DOUBLE_EQ(first.yaw, second.yaw);
}

TEST(OutputSmoother, ConfidentRelocalizationIsAppliedAtOnce) {
    OutputSmoother smoother;
    Pose2D odom{0.0, 0.0, 0.0};
    smoother.update({0.0, 0.0, 0.0}, odom, 0.0, false, 0.01);
    // Far but uncertain: rate limited
    Pose2D slow = smoother.update({1.0, 0.0, 0.0}, odom, 0.1, false, 0.5);
    EXPECT_NEAR(compose(slow, odom).x, 0.01, 1e-9);
    // Far and confident: snap
    Pose2D snapped = smoother.update({1.0, 0.0, 0.0}, odom, 0.1, false, 0.05);
    EXPECT_NEAR(compose(snapped, odom).x, 1.0, 1e-9);
    EXPECT_EQ(smoother.snaps(), 1u);
}

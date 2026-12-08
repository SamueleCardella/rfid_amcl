#include "rfid_amcl/rfid_amcl_node.h"

// Constructor implementation
RfidAmclNode::RfidAmclNode() : Node("rfid_amcl") {
    RCLCPP_INFO(this->get_logger(), "Node 'rfid_amcl' has started.");

    m_tfBroadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    ParticleFilterConfig config;
    // Particle count
    config.minParticles = this->declare_parameter<int>("min_particles", config.minParticles);
    config.maxParticles = this->declare_parameter<int>("max_particles", config.maxParticles);
    // Initial cloud
    config.initSigmaXY = this->declare_parameter<double>("init_sigma_xy", config.initSigmaXY);
    config.initSigmaYaw = this->declare_parameter<double>("init_sigma_yaw", config.initSigmaYaw);
    config.useInitialPoseCovariance = this->declare_parameter<bool>("use_initial_pose_covariance",
                                                                    config.useInitialPoseCovariance);
    // Measurement model
    config.phaseSigma = this->declare_parameter<double>("phase_sigma", config.phaseSigma);
    config.adaptiveKappa = this->declare_parameter<bool>("adaptive_kappa", config.adaptiveKappa);
    config.kappaWarmupDistance = this->declare_parameter<double>("kappa_warmup_distance", config.kappaWarmupDistance);
    config.memoryLength = this->declare_parameter<double>("memory_length", config.memoryLength);
    config.rfidSyncTolerance = this->declare_parameter<double>("rfid_sync_tolerance", config.rfidSyncTolerance);
    // Process noise
    config.alpha1 = this->declare_parameter<double>("alpha1", config.alpha1);
    config.alpha2 = this->declare_parameter<double>("alpha2", config.alpha2);
    config.alpha3 = this->declare_parameter<double>("alpha3", config.alpha3);
    config.alpha4 = this->declare_parameter<double>("alpha4", config.alpha4);
    // Resampling
    config.resampleNeffRatio = this->declare_parameter<double>("resample_neff_ratio", config.resampleNeffRatio);
    config.resampleMinDistance = this->declare_parameter<double>("resample_min_distance", config.resampleMinDistance);
    config.kldErr = this->declare_parameter<double>("kld_err", config.kldErr);
    config.kldZ = this->declare_parameter<double>("kld_z", config.kldZ);
    config.binSizeXY = this->declare_parameter<double>("bin_size_xy", config.binSizeXY);
    config.binSizeYaw = this->declare_parameter<double>("bin_size_yaw", config.binSizeYaw);
    // Recovery
    config.recoveryAlphaSlow = this->declare_parameter<double>("recovery_alpha_slow", config.recoveryAlphaSlow);
    config.recoveryAlphaFast = this->declare_parameter<double>("recovery_alpha_fast", config.recoveryAlphaFast);
    config.maxInjectionRatio = this->declare_parameter<double>("max_injection_ratio", config.maxInjectionRatio);
    config.injectionRadius = this->declare_parameter<double>("injection_radius", config.injectionRadius);
    config.injectionYawSigma = this->declare_parameter<double>("injection_yaw_sigma", config.injectionYawSigma);
    // 0 draws a random seed; any other value makes runs repeatable
    config.randomSeed = static_cast<unsigned int>(this->declare_parameter<int>("random_seed", 0));
    // Standstill detection on the odometry pose
    config.stationaryLinVel = this->declare_parameter<double>("stationary_lin_vel", config.stationaryLinVel);
    config.stationaryAngVel = this->declare_parameter<double>("stationary_ang_vel", config.stationaryAngVel);
    config.stationaryTime = this->declare_parameter<double>("stationary_time", config.stationaryTime);

    // Output: limits on the correction of map -> odom
    OutputSmoother::Config smoother;
    smoother.maxCorrectionLin = this->declare_parameter<double>("max_correction_lin", smoother.maxCorrectionLin);
    smoother.maxCorrectionAng = this->declare_parameter<double>("max_correction_ang", smoother.maxCorrectionAng);
    smoother.snapDistance = this->declare_parameter<double>("snap_distance", smoother.snapDistance);
    smoother.snapMaxStd = this->declare_parameter<double>("snap_max_std", smoother.snapMaxStd);
    m_smoother = OutputSmoother(smoother);
    // false: publish the filter estimate as it is (for comparisons)
    m_smoothOutput = this->declare_parameter<bool>("smooth_output", true);

    // Topics and output
    std::string odometry_topic = this->declare_parameter<std::string>("odometry_topic", "/odom");
    std::string tag_array_topic = this->declare_parameter<std::string>("tag_array_topic", "/rfid_tags");
    std::string set_initial_pose_topic = this->declare_parameter<std::string>("set_initial_pose_topic", "/initialpose");
    m_debug = this->declare_parameter<bool>("debug", false);
    m_pubOdomFiltered = this->declare_parameter<bool>("pub_odom_filtered", false);

    // Reference tags and phase model: wavelength and antenna phase centre
    // (x, y in the robot frame, z height above the floor)
    RfidTagsInfo tagInfo;
    tagInfo.setPhaseModel(this->declare_parameter<double>("wavelength", 0.34),
                          this->declare_parameter<double>("antenna_x", 0.0),
                          this->declare_parameter<double>("antenna_y", 0.0),
                          this->declare_parameter<double>("antenna_z", 0.0));
    int tag_numbers = this->declare_parameter<int>("tag_numbers", 0);
    for(int i = 0; i < tag_numbers; i++) {
        std::string tagKey = "tag_" + std::to_string(i);
        std::string tag_id = this->declare_parameter<std::string>(tagKey + ".id", std::to_string(i));
        geometry_msgs::msg::PoseStamped tagPose;
        tagPose.pose.position.x = this->declare_parameter<double>(tagKey + ".x", 0.0);
        tagPose.pose.position.y = this->declare_parameter<double>(tagKey + ".y", 0.0);
        tagPose.pose.position.z = this->declare_parameter<double>(tagKey + ".z", 0.0);
        tagInfo.addTagInfo(tag_id, tagPose);
        RCLCPP_INFO(this->get_logger(), "Tag ID: %s, Position: [x: %f, y: %f, z: %f]",
                tag_id.c_str(),
                tagPose.pose.position.x,
                tagPose.pose.position.y,
                tagPose.pose.position.z);
    }

    // Create subscribers
    m_odometrySub = this->create_subscription<nav_msgs::msg::Odometry>(
        odometry_topic, 10, std::bind(&RfidAmclNode::odometryCallback, this, std::placeholders::_1));
    m_tagArraySub = this->create_subscription<rfid_msgs::msg::TagArray>(
        tag_array_topic, 10, std::bind(&RfidAmclNode::tagArrayCallback, this, std::placeholders::_1));
    m_initialPoseSub = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        set_initial_pose_topic, 10, std::bind(&RfidAmclNode::initialPoseCallback, this, std::placeholders::_1));
    m_particlesPub = this->create_publisher<visualization_msgs::msg::MarkerArray>("rfid_amcl/particles", 10);
    m_odomFilteredPub = this->create_publisher<nav_msgs::msg::Odometry>("/odom/filtered", 10);

    m_particleFilter.init(config, tagInfo);

    // Create a timer to call the step function periodically
    double step_frequency = this->declare_parameter<double>("step_frequency", 10.0);
    auto period = std::chrono::duration<double>(1.0 / step_frequency);
    // Timer on the node clock: with use_sim_time it follows the simulation
    m_timer = rclcpp::create_timer(this, this->get_clock(),
                                   std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                                   std::bind(&RfidAmclNode::step, this));
    // Log parameters
    RCLCPP_INFO(this->get_logger(), "particles: %d-%d, phase_sigma: %.3f rad, memory_length: %.2f m",
                config.minParticles, config.maxParticles, config.phaseSigma, config.memoryLength);
}

void RfidAmclNode::step() {
    auto lastOdom = m_particleFilter.getLastOdom();
    if(!m_particleFilter.isRunning() || !lastOdom) {
        return;
    }
    Pose2D estimate = toPose2D(m_particleFilter.getBestParticlePose());
    const auto& cov = m_particleFilter.getCovariance();

    rclcpp::Time now = this->get_clock()->now();
    double dt = m_haveLastStep ? (now - m_lastStepTime).seconds() : 0.0;
    m_lastStepTime = now;
    m_haveLastStep = true;
    double estimateStd = std::sqrt(std::max(cov[0], cov[4]));
    unsigned int snaps = m_smoother.snaps();
    if(!m_smoothOutput) {
        m_smoother.reset();
    }
    Pose2D mapToOdom = m_smoother.update(estimate, m_particleFilter.getOdomAtEstimate(), dt,
                                         m_particleFilter.isStationary(), estimateStd);
    if(m_smoother.snaps() != snaps) {
        RCLCPP_INFO(this->get_logger(), "Estimate far from the published pose: correction applied at once.");
    }

    if(m_debug) {
        publishParticles();
    }
    ParticleFilterStats stats = m_particleFilter.getStats();
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "N=%zu Neff=%.0f bestC=%.3f kappa=%.2f clusters=%zu resamples=%zu injected=%zu "
                         "w_slow=%.3f w_fast=%.3f %s",
                         stats.particles, stats.neff, stats.bestC, stats.kappa, stats.clusters,
                         stats.resamples, stats.injected, stats.wSlow, stats.wFast,
                         stats.stationary ? "stopped" : "moving");
    if(m_pubOdomFiltered) {
        // Robot pose in map: published map -> odom composed with the latest odometry
        nav_msgs::msg::Odometry odomFiltered;
        odomFiltered.header.stamp = lastOdom->header.stamp;
        odomFiltered.header.frame_id = "map";
        odomFiltered.child_frame_id = lastOdom->child_frame_id.empty() ? "base_footprint" : lastOdom->child_frame_id;
        odomFiltered.pose.pose = toPoseMsg(compose(mapToOdom, toPose2D(lastOdom->pose.pose)));
        odomFiltered.twist = lastOdom->twist;
        // x, y, yaw block of the 6x6 covariance (x y z roll pitch yaw)
        const int rows[3] = {0, 1, 5};
        for(int r = 0; r < 3; r++) {
            for(int c = 0; c < 3; c++) {
                odomFiltered.pose.covariance[rows[r] * 6 + rows[c]] = cov[r * 3 + c];
            }
        }
        m_odomFilteredPub->publish(odomFiltered);
    }
    publishTf(mapToOdom);
}

void RfidAmclNode::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    m_particleFilter.odomUpdate(msg);
}

void RfidAmclNode::tagArrayCallback(const rfid_msgs::msg::TagArray::SharedPtr msg) {
    m_particleFilter.rfidUpdate(msg);
}

void RfidAmclNode::initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Initial pose received: starting the filter.");
    m_particleFilter.start(msg->pose);
    m_smoother.reset();
}

void RfidAmclNode::publishTf(const Pose2D& mapToOdom) {
    geometry_msgs::msg::TransformStamped msg;
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "map";
    msg.child_frame_id = "odom";
    msg.transform.translation.x = mapToOdom.x;
    msg.transform.translation.y = mapToOdom.y;
    msg.transform.rotation.z = std::sin(mapToOdom.yaw / 2.0);
    msg.transform.rotation.w = std::cos(mapToOdom.yaw / 2.0);
    m_tfBroadcaster->sendTransform(msg);
}

void RfidAmclNode::publishParticles() {
    const auto& particles = m_particleFilter.getParticles();
    size_t bestIndex = m_particleFilter.getBestParticleIndex();
    visualization_msgs::msg::MarkerArray markerArray;
    // Clear old markers
    visualization_msgs::msg::Marker clearMarker;
    clearMarker.action = visualization_msgs::msg::Marker::DELETEALL;
    markerArray.markers.push_back(clearMarker);
    auto stamp = this->get_clock()->now();
    for (size_t id = 0; id < particles.size(); id++) {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = stamp;
        marker.ns = "particles";
        marker.id = static_cast<int>(id);
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose = particles[id].getCurrentPose();
        marker.scale.x = 0.1;
        marker.scale.y = 0.01;
        marker.scale.z = 0.01;
        marker.color.b = 1.0f;
        marker.color.a = 1.0f;
        if(id == bestIndex) {
            // Heaviest particle in green, drawn larger
            marker.color.g = 1.0f;
            marker.color.b = 0.0f;
            marker.scale.x = 0.2;
            marker.scale.y = 0.03;
            marker.scale.z = 0.03;
        }
        markerArray.markers.push_back(marker);
    }
    m_particlesPub->publish(markerArray);
}

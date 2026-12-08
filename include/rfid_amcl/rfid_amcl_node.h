#ifndef RFID_AMCL_NODE_H
#define RFID_AMCL_NODE_H

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "rfid_msgs/msg/tag_array.hpp"
#include "particle_filter.h"
#include "output_smoother.h"
#include "tf2_ros/transform_broadcaster.h"

class RfidAmclNode : public rclcpp::Node {
public:
    RfidAmclNode();

private:
    // Particle filter
    ParticleFilter m_particleFilter;
    rclcpp::TimerBase::SharedPtr m_timer;
    // Subscribers
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odometrySub;
    rclcpp::Subscription<rfid_msgs::msg::TagArray>::SharedPtr m_tagArraySub;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr m_initialPoseSub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_particlesPub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odomFilteredPub;

    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tfBroadcaster;

    // Continuous output: rate-limited map -> odom correction
    OutputSmoother m_smoother;
    rclcpp::Time m_lastStepTime;
    bool m_haveLastStep = false;
    bool m_smoothOutput = true;

    bool m_debug;
    bool m_pubOdomFiltered;

    // Callback functions
    void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void tagArrayCallback(const rfid_msgs::msg::TagArray::SharedPtr msg);
    void initialPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

    void publishParticles();

    void step();
    void publishTf(const Pose2D& mapToOdom);
};

#endif // RFID_AMCL_NODE_H

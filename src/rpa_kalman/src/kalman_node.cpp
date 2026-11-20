#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/LaserScan.h>
#include <pointmatcher/PointMatcher.h>
#include <Eigen/Dense>
#include <cmath>
#include "rpa_kalman/ekf.h"

// Standard deviations for covariance matrices: 
#define SIGMA_V 0.05
#define SIGMA_W 0.05
#define SIGMA_DX 0.02
#define SIGMA_DY 0.02
#define SIGMA_DPHI 0.01


// libpointmatcher typedef
typedef PointMatcher<float> PM;
typedef PM::DataPoints DP;

EKF ekf;
PM::ICP icp;
DP previous_PC;
bool has_previous_PC = false;
ros::Time last_odom_time;

Eigen::Matrix2d M;   // odometry noise (v, omega)
Eigen::Matrix3d Q;   // ICP noise (dx, dy, dphi)

// PREDICTION CALLBACK
void odomCallback(const nav_msgs::Odometry::ConstPtr& msg){
    const double v = msg->twist.twist.linear.x;
    const double omega = msg->twist.twist.angular.z;

    // first message: start the filter in (0, 0, 0)
    if (!ekf.initialized()) {
        ekf.init(Eigen::Vector3d::Zero(), 0.0001 * Eigen::Matrix3d::Identity());
        last_odom_time = msg->header.stamp;
        return;
    }

    const double dt = (msg->header.stamp - last_odom_time).toSec();
    last_odom_time = msg->header.stamp;
    if (dt <= 0) return;

    ekf.predict(v, omega, dt, M);
}

// UPDATE CALLBACK
void laserScanCallback(const sensor_msgs::LaserScan::ConstPtr& msg){
    //avoid update before prediction at initialization
    if (!ekf.initialized()) return;

    // Convert the ranges (polar) into 2D points (x, y, 1) in the laser frame
    const size_t n_rays = msg->ranges.size();
    Eigen::MatrixXf features(3, n_rays);
    size_t count = 0; // number of valid points
    for (size_t i = 0; i < n_rays; ++i) {
        const float r = msg->ranges[i];
        if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max)
            continue;
        const float angle = msg->angle_min + i * msg->angle_increment;
        features(0, count) = r * std::cos(angle);
        features(1, count) = r * std::sin(angle);
        features(2, count) = 1.0f;
        ++count;
    }
    features.conservativeResize(Eigen::NoChange, count);
    
    /*
    if (count < 20) {   // almost empty scan: skip it
        has_previous_PC = false;
        ekf.resetReference();
        return;
    }
    */

    //Creating the Data Point object
    DP::Labels labels;
    labels.push_back(DP::Label("x", 1));
    labels.push_back(DP::Label("y", 1));
    labels.push_back(DP::Label("pad", 1));
    DP current_PC(features, labels);

    // first scan: nothing to compare with
    if (!has_previous_PC) {
        previous_PC = current_PC;
        has_previous_PC = true;
        ekf.resetReference();
        return;
    }

    // Initial guess for ICP: motion predicted by the EKF since the previous scan,
    // expressed in the robot frame at the previous scan
    const Eigen::Vector3d mu = ekf.mu();
    const Eigen::Vector3d prev = ekf.prevPose();
    const double c = std::cos(prev(2));
    const double s = std::sin(prev(2));
    const double gx =  c * (mu(0) - prev(0)) + s * (mu(1) - prev(1));
    const double gy = -s * (mu(0) - prev(0)) + c * (mu(1) - prev(1));
    const double gth = mu(2) - prev(2);

    PM::TransformationParameters guess(3, 3);
    guess << std::cos(gth), -std::sin(gth), gx,
             std::sin(gth),  std::cos(gth), gy,
             0, 0, 1;

    // ICP: reading = current scan, reference = previous scan
    PM::TransformationParameters T;
    try {
        T = icp(current_PC, previous_PC, guess);
    } catch (const PM::ConvergenceError& e) {
        ROS_WARN("ICP did not converge");
        previous_PC = current_PC;
        ekf.resetReference();
        return;
    }
    previous_PC = current_PC;

    // Measurement: pose of the robot now, seen from the robot at the previous scan
    const double dx  = T(0, 2);
    const double dy  = T(1, 2);
    const double dth = std::atan2(T(1, 0), T(0, 0));
    const Eigen::Vector3d z(dx, dy, dth);

    ekf.update(z, Q);

    ROS_INFO("ICP: dx=%.3f dy=%.3f dth=%.3f | EKF: x=%.3f y=%.3f phi=%.3f",
             dx, dy, dth, ekf.mu()(0), ekf.mu()(1), ekf.mu()(2));
}

int main(int argc, char** argv){
    ros::init(argc, argv, "kalman_node");
    ros::NodeHandle nh;

    // Noise matrices (to be tuned)
    M << SIGMA_V*SIGMA_V, 0,
         0, SIGMA_W*SIGMA_W;            // std of v [m/s] and omega [rad/s]
    Q << SIGMA_DX*SIGMA_DX, 0, 0,
         0, SIGMA_DY*SIGMA_DY, 0,
         0, 0, SIGMA_DPHI*SIGMA_DPHI;         // std of dx, dy [m] and dphi [rad]

    icp.setDefault();

    ros::Subscriber odom_sub = nh.subscribe("/odom", 50, odomCallback);
    ros::Subscriber scan_sub = nh.subscribe("/limo/scan", 1, laserScanCallback);

    ros::spin();
    return 0;
}

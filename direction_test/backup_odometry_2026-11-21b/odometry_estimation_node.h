#ifndef ODOMETRY_ESTIMATION_NODE_H
#define ODOMETRY_ESTIMATION_NODE_H

#include <chrono>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64.hpp>
#include <vector>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <vesc_msgs/msg/vesc_state_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

using Clock = std::chrono::high_resolution_clock;
using TimePoint = std::chrono::time_point<Clock>;

constexpr double WHEEL_RADIUS = 0.1616; // nominal (rope-calibrated) radius of the wheels in meters
// Per-wheel effective radii (wheel test 2026-11-21: 24 m corridor driven straight, the left wheel
// reported 27.702 m and the right 26.178 m with 0.1616). Same mean distance, no false turning.
constexpr double WHEEL_RADIUS_LEFT = 0.15715;
constexpr double WHEEL_RADIUS_RIGHT = 0.16630;
constexpr double VEHICLE_TRACK = 0.534; // distance between the centers of the left and right wheels

struct VehicleState {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  
  //To publish translational and rotational velocities
  double linear_velocity = 0.0;
  double angular_velocity = 0.0;

};

class OdometryEstimator : public rclcpp::Node {
 public:
  OdometryEstimator();

 private:
  void handleRightWheelInput(const vesc_msgs::msg::VescStateStamped::SharedPtr msg);
  void handleLeftWheelInput(const vesc_msgs::msg::VescStateStamped::SharedPtr msg);
  // double handleImuInput(const sensor_msgs::msg::Imu::SharedPtr msg);
  void publish();
  VehicleState calculateNextState(double rpm_left_wheel, double rpm_right_wheel, VehicleState prev_state, double dt);
  double wrapAngle(double angle);

  VehicleState state_{0.0, 0.0, 0.0};
  std::vector<double> rpms_left_;
  std::vector<double> rpms_right_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<vesc_msgs::msg::VescStateStamped>::SharedPtr right_wheel_subscriber_;
  rclcpp::Subscription<vesc_msgs::msg::VescStateStamped>::SharedPtr left_wheel_subscriber_;
  // rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;
  TimePoint previous_time_{};
};

#endif  // ODOMETRY_ESTIMATION_NODE_H

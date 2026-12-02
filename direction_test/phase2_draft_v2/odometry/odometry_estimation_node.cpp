


#include "odometry_estimation_node.h"
#include <vesc_msgs/msg/vesc_state_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <numeric>
#include <cmath>

using namespace std::chrono_literals;

OdometryEstimator::OdometryEstimator() : Node("odometry_publisher")
{
  // 1. Updated subscriptions to target the structured core VESC status streams
  right_wheel_subscriber_ = this->create_subscription<vesc_msgs::msg::VescStateStamped>(
      "/sensors/core_right", 30,
      std::bind(&OdometryEstimator::handleRightWheelInput, this, std::placeholders::_1));
  left_wheel_subscriber_ = this->create_subscription<vesc_msgs::msg::VescStateStamped>(
      "/sensors/core_left", 30,
      std::bind(&OdometryEstimator::handleLeftWheelInput, this, std::placeholders::_1));

  publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  timer_ = this->create_wall_timer(100ms, std::bind(&OdometryEstimator::publish, this));
  
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  // publish_tf: set false when an EKF (robot_localization) owns odom -> base_footprint
  publish_tf_ = this->declare_parameter<bool>("publish_tf", true);
  RCLCPP_INFO(this->get_logger(), "publish_tf: %s", publish_tf_ ? "true" : "false");

  previous_time_ = Clock::now();
}

void OdometryEstimator::handleRightWheelInput(const vesc_msgs::msg::VescStateStamped::SharedPtr msg)
{
  // Extract raw ERPM speed string
  double erpm = msg->state.speed;
  
  // Convert ERPM to Mechanical Motor RPM (8 Poles / 4 pole Pairs)
  double rpm_right_motor = erpm / 4.0;
  
  // Apply the 9.6115 hardware gear reduction ratio
  double rpm_right_wheel = rpm_right_motor / 9.6115;
  
  rpms_right_.push_back(rpm_right_wheel);
}

void OdometryEstimator::handleLeftWheelInput(const vesc_msgs::msg::VescStateStamped::SharedPtr msg)
{
  double erpm = msg->state.speed;
  
  // Convert ERPM to Mechanical Motor RPM (8 Poles / 4 pole Pairs)
  double rpm_left_motor = erpm / 4.0;
  
  // Apply the 9.6115 hardware gear reduction ratio
  double rpm_left_wheel = rpm_left_motor / 9.6115;
  
  rpms_left_.push_back(rpm_left_wheel);
}

void OdometryEstimator::publish()
{
  TimePoint current_time = Clock::now();
  std::chrono::duration<double> dt = current_time - previous_time_;

  // 2. Switched from int to double to preserve sub-integer rolling resolution at low speeds
  double rpm_left_avg = 0.0;
  double rpm_right_avg = 0.0;

  if (!rpms_left_.empty()) {
    rpm_left_avg = std::accumulate(rpms_left_.begin(), rpms_left_.end(), 0.0) / rpms_left_.size();
  }
  if (!rpms_right_.empty()) {
    rpm_right_avg = std::accumulate(rpms_right_.begin(), rpms_right_.end(), 0.0) / rpms_right_.size();
  }

  rpms_left_.clear();
  rpms_right_.clear();

  // Process kinematics with the float layout
  VehicleState new_state = calculateNextState(rpm_left_avg, rpm_right_avg, state_, dt.count());

  tf2::Quaternion quat;
  quat.setRPY(0.0, 0.0, new_state.yaw);

  auto message = nav_msgs::msg::Odometry();
  message.header.stamp = this->get_clock()->now();
  message.header.frame_id = "odom";
  message.child_frame_id = "base_footprint";
  message.pose.pose.position.x = new_state.x;
  message.pose.pose.position.y = new_state.y;
  message.pose.pose.orientation.x = quat.x();
  message.pose.pose.orientation.y = quat.y();
  message.pose.pose.orientation.z = quat.z();
  message.pose.pose.orientation.w = quat.w();

  // Covariances
  message.pose.covariance[0]  = 0.05;   
  message.pose.covariance[7]  = 0.05;   
  message.pose.covariance[14] = 1e6;    
  message.pose.covariance[21] = 1e6;    
  message.pose.covariance[28] = 1e6;    
  message.pose.covariance[35] = 0.1;    

  message.twist.covariance[0]  = 0.05;  
  message.twist.covariance[7]  = 1e6;   
  message.twist.covariance[14] = 1e6;   
  message.twist.covariance[21] = 1e6;   
  message.twist.covariance[28] = 1e6;   
  message.twist.covariance[35] = 0.1;   

  message.twist.twist.linear.x = new_state.linear_velocity;
  message.twist.twist.angular.z = new_state.angular_velocity;

  publisher_->publish(message);

  // publish TF from odom to base_link

  //create the transform message
  geometry_msgs::msg::TransformStamped odom_tf;

  // time stamp and frame IDs matching URDF tree structure
  odom_tf.header.stamp = message.header.stamp;
  odom_tf.header.frame_id = "odom";
  odom_tf.child_frame_id = "base_footprint";

  // set the translation
  odom_tf.transform.translation.x = new_state.x;
  odom_tf.transform.translation.y = new_state.y;
  odom_tf.transform.translation.z = 0.0;

  // Set the rotation (quaternion)
  odom_tf.transform.rotation.x = quat.x();
  odom_tf.transform.rotation.y = quat.y();
  odom_tf.transform.rotation.z = quat.z();
  odom_tf.transform.rotation.w = quat.w();

  // Broadcast the transform (unless an EKF publishes it)
  if (publish_tf_) {
    tf_broadcaster_->sendTransform(odom_tf);
  }

  state_ = new_state;
  previous_time_ = current_time;
}

// 3. Changed signatures to capture double wheel speeds cleanly
VehicleState OdometryEstimator::calculateNextState(double rpm_left_wheel, double rpm_right_wheel, VehicleState prev_state, double dt)
{
  VehicleState new_state{};
  
  // Double types prevent integer conversion truncations before multiplication happens
  double v_l = (rpm_left_wheel / 60.0) * 2.0 * WHEEL_RADIUS_LEFT * M_PI;
  double v_r = (rpm_right_wheel / 60.0) * 2.0 * WHEEL_RADIUS_RIGHT * M_PI;
  
  double angular_vel = (v_r - v_l) / VEHICLE_TRACK;
  double linear_vel = (v_l + v_r) / 2.0;
  double d_l = v_l * dt;
  double d_r = v_r * dt;
  double d = (d_l + d_r) / 2.0;
  double dyaw = (d_r - d_l) / VEHICLE_TRACK;

  new_state.x = prev_state.x + d * std::cos(prev_state.yaw + dyaw / 2.0);
  new_state.y = prev_state.y + d * std::sin(prev_state.yaw + dyaw / 2.0);
  new_state.yaw = wrapAngle(prev_state.yaw + dyaw);
  
  new_state.linear_velocity = linear_vel;
  new_state.angular_velocity = angular_vel;

  return new_state;
}

double OdometryEstimator::wrapAngle(double angle)
{
  while (angle >= 2 * M_PI) {
    angle -= 2 * M_PI;
  }
  while (angle < 0) {
    angle += 2 * M_PI;
  }
  return angle;
}

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdometryEstimator>());
  rclcpp::shutdown();
  return 0;
}


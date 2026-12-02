#include "vehicle_models.h"
#include <string>
#include <cmath>
#include <limits>


std::unique_ptr<VehicleModel> VehicleModel::createConcreteVehicleModel(std::string model_name)
{
  if (model_name.compare("DifferentialDrive") == 0) {
    return DifferentialDriveModel::create();
  }
  else {
    return DifferentialDriveModel::create();
  }
}

std::unique_ptr<VehicleModel> DifferentialDriveModel::create()
{
  return VehicleModelPtr{new DifferentialDriveModel};
}

DifferentialDriveModel::DifferentialDriveModel()
{
  // Intentionally blank
}

VehicleState DifferentialDriveModel::calculateNextState(int rpm_left_wheel, int rpm_right_wheel,
                                                        VehicleState prev_state, double dt)
{
  VehicleState new_state{};
  // calculate wheel velocities
  double v_l = static_cast<double>(rpm_left_wheel / 60.0 ) * 2.0 * WHEEL_RADIUS * M_PI;
  double v_r = static_cast<double>(rpm_right_wheel / 60.0 ) * 2.0 * WHEEL_RADIUS * M_PI;

  // calculate angular velocity
  double angular_vel = (v_r - v_l) / VEHICLE_TRACK;
  double linear_vel = (v_l + v_r)/2.0 ;
  
  double d = linear_vel * dt;
  double dyaw = angular_vel * dt;

  // Runge-Kutta 2nd order method for better accuracy
  new_state.x= (prev_state.x + d*std::cos(prev_state.yaw + (dyaw/2.0)));
  new_state.y= (prev_state.y + d*std::sin(prev_state.yaw + (dyaw/2.0)));
  new_state.yaw = HelperMethods::wrapAngle(prev_state.yaw + dyaw);
  return new_state;
}

double HelperMethods::wrapAngle(double angle)
{
  while (angle >= 2 * M_PI) {
    angle -= 2 * M_PI;
  }
  while (angle < 0) {
    angle += 2 * M_PI;
  }
  return angle;
}

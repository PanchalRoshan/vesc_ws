#ifndef VEHICLE_MODELS_H
#define VEHICLE_MODELS_H

#include <memory>
#include <string>

class VehicleModel;
using VehicleModelPtr = std::unique_ptr<VehicleModel>;

constexpr double WHEEL_RADIUS = 0.1616;
constexpr double VEHICLE_TRACK = 0.534;  // distance between the centers of the two wheels

struct VehicleState {
  double x;
  double y;
  double yaw;
};

// Pure virtual interface for vehicle models
class VehicleModel {
 public:
  static std::unique_ptr<VehicleModel> createConcreteVehicleModel(std::string model_name);
  virtual VehicleState calculateNextState(int rpm_left_wheel, int rpm_right_wheel,
                                          VehicleState prev_state, double dt) = 0;
  virtual ~VehicleModel() = default; // Added explicit virtual destructor for clean memory management
}; 

class DifferentialDriveModel : public VehicleModel {
 public:
  VehicleState calculateNextState(int rpm_left_wheel, int rpm_right_wheel, VehicleState prev_state,
                                  double dt) override;

 private:
  DifferentialDriveModel();
  static std::unique_ptr<VehicleModel> create();

  friend class VehicleModel; // Grants base class factory model generation access
};

class HelperMethods {
 public:
  static double wrapAngle(double angle);
};

#endif  // VEHICLE_MODELS_H

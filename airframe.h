#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>
#include <drake/common/eigen_types.h>

namespace quadcopter {
namespace simulation {

/// Airframe block — Nonlinear 6DOF rigid body dynamics.
///
/// Internal state: 13-dimensional continuous state vector
///   [x, y, z, dx, dy, dz, qw, qx, qy, qz, p, q, r]
///   Quaternion-based attitude representation internally.
///
/// Input port 0: Motor thrust commands (4-dimensional)
///   [motor_front_right, motor_front_left, motor_back_right, motor_back_left]
///
/// Input port 1: Environment signal (4-dimensional)
///   [gravity_x, gravity_y, gravity_z, air_pressure]
///
/// Output port 0: Airframe states in Euler representation (12-dimensional)
///   [x, y, z, dx, dy, dz, roll, pitch, yaw, p, q, r]
///
/// Uses F450 frame parameters:
///   mass = 1.0 kg, arm_length = 0.225 m
///   Ixx = 0.0082, Iyy = 0.0082, Izz = 0.0149 kg*m^2
///   X-configuration motor layout.
class Airframe final : public drake::systems::LeafSystem<double> {
 public:
  Airframe();

  const drake::systems::InputPort<double>& get_thrust_input_port() const;
  const drake::systems::InputPort<double>& get_environment_input_port() const;
  const drake::systems::OutputPort<double>& get_states_output_port() const;

 private:
  void DoCalcTimeDerivatives(
      const drake::systems::Context<double>& context,
      drake::systems::ContinuousState<double>* derivatives) const override;

  void CalcStatesOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  Eigen::Vector3d QuaternionToEuler(double qw, double qx, double qy,
                                     double qz) const;

  Eigen::Matrix3d QuaternionToRotationMatrix(double qw, double qx, double qy,
                                              double qz) const;

  static constexpr double kMass = 1.0;
  static constexpr double kArmLength = 0.225;
  static constexpr double kIxx = 0.0082;
  static constexpr double kIyy = 0.0082;
  static constexpr double kIzz = 0.0149;
  static constexpr double kThrustToTorqueRatio = 0.0245;

  int thrust_input_port_index_{};
  int environment_input_port_index_{};
  int states_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
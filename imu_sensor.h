#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>
#include <drake/common/eigen_types.h>

namespace quadcopter {
namespace simulation {

/// Ideal IMU sensor.
/// Input port 0: Airframe states (12-dimensional)
///   [x, y, z, dx, dy, dz, roll, pitch, yaw, p, q, r]
/// Input port 1: Environment signal (4-dimensional)
///   [gravity_x, gravity_y, gravity_z, air_pressure]
///
/// Output port 0: IMU data (6-dimensional)
///   [accel_x_body, accel_y_body, accel_z_body, gyro_p, gyro_q, gyro_r]
///
/// In ideal mode: outputs true body-frame accelerations and angular rates.
/// Body-frame acceleration includes gravity (as a real IMU would measure).
class ImuSensor final : public drake::systems::LeafSystem<double> {
 public:
  ImuSensor();

  const drake::systems::InputPort<double>& get_states_input_port() const;
  const drake::systems::InputPort<double>& get_environment_input_port() const;
  const drake::systems::OutputPort<double>& get_imu_output_port() const;

 private:
  void CalcImuOutput(const drake::systems::Context<double>& context,
                     drake::systems::BasicVector<double>* output) const;

  /// Builds rotation matrix (earth to body) from Euler angles (ZYX).
  Eigen::Matrix3d EulerToRotationMatrixTranspose(double roll, double pitch,
                                                  double yaw) const;

  int states_input_port_index_{};
  int environment_input_port_index_{};
  int imu_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
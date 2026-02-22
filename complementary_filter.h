#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>

namespace quadcopter {
namespace simulation {

/// Classic complementary filter for orientation estimation.
/// Input port 0: Processed IMU data (6-dimensional)
///   [accel_x, accel_y, accel_z, gyro_p, gyro_q, gyro_r]
/// Input port 1: Yaw vision data (1-dimensional)
///   [yaw_vis]
/// Input port 2: Valid vision flag (1-dimensional)
///   [flag]
///
/// Output port 0: Orientation estimate + angular rates (6-dimensional)
///   [roll_est, pitch_est, yaw_est, p, q, r]
///
/// Continuous state: [roll_est, pitch_est, yaw_est]
class ComplementaryFilter final : public drake::systems::LeafSystem<double> {
 public:
  ComplementaryFilter();

  const drake::systems::InputPort<double>& get_imu_input_port() const;
  const drake::systems::InputPort<double>& get_yaw_vis_input_port() const;
  const drake::systems::InputPort<double>& get_valid_vis_flag_input_port() const;

  const drake::systems::OutputPort<double>& get_orientation_output_port() const;

 private:
  void DoCalcTimeDerivatives(
      const drake::systems::Context<double>& context,
      drake::systems::ContinuousState<double>* derivatives) const override;

  void CalcOrientationOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  static constexpr double kAlpha = 0.98;
  static constexpr double kYawCorrectionGain = 1.0;

  int imu_input_port_index_{};
  int yaw_vis_input_port_index_{};
  int valid_vis_flag_input_port_index_{};
  int orientation_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
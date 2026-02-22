#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>

namespace quadcopter {
namespace simulation {

/// Sensor preprocessing block.
/// Input port 0: IMU data (6-dimensional)
///   [accel_x, accel_y, accel_z, gyro_p, gyro_q, gyro_r]
/// Input port 1: Vision data (3-dimensional)
///   [dx_vis, dy_vis, yaw_vis]
/// Input port 2: Use position vision flag (1-dimensional)
///   [flag]  (1.0 = use, 0.0 = don't use)
///
/// Output port 0: Processed IMU data (6-dimensional)
///   [accel_x_body, accel_y_body, accel_z_body, gyro_p, gyro_q, gyro_r]
///   Accel passed through FIR, gyro r passed through IIR.
/// Output port 1: Yaw vision data (1-dimensional)
///   [yaw_vis]
/// Output port 2: Valid vision flag (1-dimensional)
///   [valid_flag]  (AND of x_vis presence and use_pos_vis_flag)
/// Output port 3: Sonar altitude data (pass-through, 1-dimensional)
///   — connected externally
/// Output port 4: Pressure delta data (pass-through, 1-dimensional)
///   — connected externally
///
/// In ideal mode: FIR and IIR are pass-through (no filtering effect).
class SensorPreprocessing final : public drake::systems::LeafSystem<double> {
 public:
  SensorPreprocessing();

  const drake::systems::InputPort<double>& get_imu_input_port() const;
  const drake::systems::InputPort<double>& get_vision_input_port() const;
  const drake::systems::InputPort<double>& get_use_vision_flag_input_port() const;

  const drake::systems::OutputPort<double>& get_processed_imu_output_port() const;
  const drake::systems::OutputPort<double>& get_yaw_vis_output_port() const;
  const drake::systems::OutputPort<double>& get_valid_vis_flag_output_port() const;
  const drake::systems::OutputPort<double>& get_xy_vis_output_port() const;

 private:
  void CalcProcessedImuOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  void CalcYawVisOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  void CalcValidVisFlagOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  void CalcXyVisOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  int imu_input_port_index_{};
  int vision_input_port_index_{};
  int use_vision_flag_input_port_index_{};

  int processed_imu_output_port_index_{};
  int yaw_vis_output_port_index_{};
  int valid_vis_flag_output_port_index_{};
  int xy_vis_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
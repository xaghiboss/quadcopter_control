#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>

namespace quadcopter {
namespace simulation {

/// Ideal sonar/ultrasonic sensor.
/// Input port 0: Airframe states (12-dimensional)
///   [x, y, z, dx, dy, dz, roll, pitch, yaw, p, q, r]
///
/// Output port 0: Sonar data (1-dimensional)
///   [altitude_above_ground]
///
/// In ideal mode: outputs true z value, clamped to [0, max_range].
/// Ground is assumed at z = 0.
class SonarSensor final : public drake::systems::LeafSystem<double> {
 public:
  SonarSensor();

  const drake::systems::InputPort<double>& get_states_input_port() const;
  const drake::systems::OutputPort<double>& get_sonar_output_port() const;

 private:
  void CalcSonarOutput(const drake::systems::Context<double>& context,
                       drake::systems::BasicVector<double>* output) const;

  // Typical ultrasonic sensor max range
  static constexpr double kMaxRange = 5.0;  // meters

  int states_input_port_index_{};
  int sonar_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
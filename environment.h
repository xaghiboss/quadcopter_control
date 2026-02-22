#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>
#include <drake/common/eigen_types.h>

namespace quadcopter {
namespace simulation {

/// Environment block.
/// Input port 0: Airframe states (12-dimensional vector)
///   [x, y, z, dx, dy, dz, roll, pitch, yaw, p, q, r]
/// Output port 0: Environment signal (4-dimensional vector)
///   [gravity_x, gravity_y, gravity_z, air_pressure]
///
/// Gravity is constant [0, 0, -9.81].
/// Air pressure follows the International Standard Atmosphere (ISA) model
/// as a function of altitude (z).
class Environment final : public drake::systems::LeafSystem<double> {
 public:
  Environment();

  const drake::systems::InputPort<double>& get_states_input_port() const;
  const drake::systems::OutputPort<double>& get_environment_output_port() const;

 private:
  void CalcEnvironmentOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  double ComputeISAPressure(double altitude) const;

  static constexpr double kSeaLevelPressure = 101325.0;
  static constexpr double kSeaLevelTemperature = 288.15;
  static constexpr double kTemperatureLapseRate = 0.0065;
  static constexpr double kGravity = 9.81;
  static constexpr double kAirGasConstant = 287.05;

  int states_input_port_index_{};
  int environment_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
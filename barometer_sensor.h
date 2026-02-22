#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>

namespace quadcopter {
namespace simulation {

/// Ideal barometer sensor.
/// Input port 0: Environment signal (4-dimensional)
///   [gravity_x, gravity_y, gravity_z, air_pressure]
///
/// Output port 0: Barometer data (1-dimensional)
///   [pressure_delta]  (current pressure - sea level pressure)
class BarometerSensor final : public drake::systems::LeafSystem<double> {
 public:
  BarometerSensor();

  const drake::systems::InputPort<double>& get_environment_input_port() const;
  const drake::systems::OutputPort<double>& get_barometer_output_port() const;

 private:
  void CalcBarometerOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  static constexpr double kSeaLevelPressure = 101325.0;  // Pa

  int environment_input_port_index_{};
  int barometer_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
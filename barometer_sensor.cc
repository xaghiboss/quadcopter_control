#include "barometer_sensor.h"

namespace quadcopter {
namespace simulation {

BarometerSensor::BarometerSensor() {
  environment_input_port_index_ =
      this->DeclareVectorInputPort("environment_signal",
                                   drake::systems::BasicVector<double>(4))
          .get_index();

  barometer_output_port_index_ =
      this->DeclareVectorOutputPort("barometer_data",
                                    drake::systems::BasicVector<double>(1),
                                    &BarometerSensor::CalcBarometerOutput)
          .get_index();
}

const drake::systems::InputPort<double>&
BarometerSensor::get_environment_input_port() const {
  return this->get_input_port(environment_input_port_index_);
}

const drake::systems::OutputPort<double>&
BarometerSensor::get_barometer_output_port() const {
  return this->get_output_port(barometer_output_port_index_);
}

void BarometerSensor::CalcBarometerOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& env =
      this->get_input_port(environment_input_port_index_).Eval(context);

  // Pressure delta = current pressure - sea level pressure
  const double pressure_delta = env[3] - kSeaLevelPressure;
  output->SetAtIndex(0, pressure_delta);
}

}  // namespace simulation
}  // namespace quadcopter
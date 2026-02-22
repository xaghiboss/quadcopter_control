#include "sonar_sensor.h"

#include <algorithm>

namespace quadcopter {
namespace simulation {

SonarSensor::SonarSensor() {
  states_input_port_index_ =
      this->DeclareVectorInputPort("airframe_states",
                                   drake::systems::BasicVector<double>(12))
          .get_index();

  sonar_output_port_index_ =
      this->DeclareVectorOutputPort("sonar_data",
                                    drake::systems::BasicVector<double>(1),
                                    &SonarSensor::CalcSonarOutput)
          .get_index();
}

const drake::systems::InputPort<double>&
SonarSensor::get_states_input_port() const {
  return this->get_input_port(states_input_port_index_);
}

const drake::systems::OutputPort<double>&
SonarSensor::get_sonar_output_port() const {
  return this->get_output_port(sonar_output_port_index_);
}

void SonarSensor::CalcSonarOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& states =
      this->get_input_port(states_input_port_index_).Eval(context);

  // Altitude is state index 2 (z), ground at z = 0
  const double altitude = states[2];

  // Clamp to valid sonar range [0, max_range]
  const double sonar_reading = std::clamp(altitude, 0.0, kMaxRange);
  output->SetAtIndex(0, sonar_reading);
}

}  // namespace simulation
}  // namespace quadcopter
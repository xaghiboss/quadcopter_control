#include "environment.h"

#include <cmath>
#include <set>

namespace quadcopter {
namespace simulation {

Environment::Environment() {
  states_input_port_index_ =
      this->DeclareVectorInputPort("airframe_states",
                                   drake::systems::BasicVector<double>(12))
          .get_index();

  // Declare output with explicit non-direct-feedthrough to break algebraic loop.
  // This is valid because the environment output (gravity + pressure) does not
  // create an instantaneous algebraic constraint with the airframe.
  environment_output_port_index_ =
      this->DeclareVectorOutputPort("environment_signal",
                                    drake::systems::BasicVector<double>(4),
                                    &Environment::CalcEnvironmentOutput,
                                    {this->nothing_ticket()})
          .get_index();
}

const drake::systems::InputPort<double>&
Environment::get_states_input_port() const {
  return this->get_input_port(states_input_port_index_);
}

const drake::systems::OutputPort<double>&
Environment::get_environment_output_port() const {
  return this->get_output_port(environment_output_port_index_);
}

void Environment::CalcEnvironmentOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& states = this->get_input_port(states_input_port_index_)
                            .Eval(context);

  const double altitude = states[2];

  output->SetAtIndex(0, 0.0);
  output->SetAtIndex(1, 0.0);
  output->SetAtIndex(2, -kGravity);
  output->SetAtIndex(3, ComputeISAPressure(altitude));
}

double Environment::ComputeISAPressure(double altitude) const {
  const double h = std::max(altitude, 0.0);
  const double exponent = kGravity / (kAirGasConstant * kTemperatureLapseRate);
  const double base = 1.0 - (kTemperatureLapseRate * h) / kSeaLevelTemperature;
  return kSeaLevelPressure * std::pow(base, exponent);
}

}  // namespace simulation
}  // namespace quadcopter
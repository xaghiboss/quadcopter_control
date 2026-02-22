#include "reference_command.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

ReferenceCommand::ReferenceCommand() {
  Eigen::VectorXd init_state = Eigen::VectorXd::Zero(7);
  state_index_ = this->DeclareDiscreteState(init_state);

  this->DeclarePeriodicDiscreteUpdateEvent(
      kDt, 0.0, &ReferenceCommand::UpdateReferences);

  states_input_port_index_ =
      this->DeclareVectorInputPort("airframe_states",
                                   drake::systems::BasicVector<double>(12))
          .get_index();

  // Output depends ONLY on discrete state.
  reference_output_port_index_ =
      this->DeclareVectorOutputPort("reference_commands",
                                    drake::systems::BasicVector<double>(5),
                                    &ReferenceCommand::CalcReferenceOutput,
                                    {this->xd_ticket()})
          .get_index();
}

const drake::systems::InputPort<double>&
ReferenceCommand::get_states_input_port() const {
  return this->get_input_port(states_input_port_index_);
}

const drake::systems::OutputPort<double>&
ReferenceCommand::get_reference_output_port() const {
  return this->get_output_port(reference_output_port_index_);
}

void ReferenceCommand::SetKeyPress(char key) {
  current_key_ = key;
}

void ReferenceCommand::ClearKeyPress() {
  current_key_ = '0';
}

drake::systems::EventStatus ReferenceCommand::UpdateReferences(
    const drake::systems::Context<double>& context,
    drake::systems::DiscreteValues<double>* discrete_state) const {
  const auto& state = context.get_discrete_state(state_index_).value();
  const auto& airframe =
      this->get_input_port(states_input_port_index_).Eval(context);

  double x_ref = state[0];
  double y_ref = state[1];
  double z_ref = state[2];
  double yaw_ref = state[3];
  double landing_flag = state[4];
  double landing_x = state[5];
  double landing_y = state[6];

  const char key = current_key_;

  if (key == 'l' && landing_flag < 0.5) {
    landing_flag = 1.0;
    landing_x = airframe[0];
    landing_y = airframe[1];
  }

  if (landing_flag > 0.5) {
    x_ref = landing_x;
    y_ref = landing_y;

    z_ref -= kLandingRate * kDt;
    if (z_ref < 0.0) {
      z_ref = 0.0;
    }
  } else {
    switch (key) {
      case 'w': x_ref += kPositionStep; break;
      case 's': x_ref -= kPositionStep; break;
      case 'a': y_ref += kPositionStep; break;
      case 'd': y_ref -= kPositionStep; break;
      case 'u': z_ref += kAltitudeStep; break;
      case 'j': z_ref -= kAltitudeStep; break;
      case 'q': yaw_ref += kYawStep; break;
      case 'e': yaw_ref -= kYawStep; break;
      default: break;
    }

    if (z_ref < 0.0) z_ref = 0.0;

    while (yaw_ref > M_PI) yaw_ref -= 2.0 * M_PI;
    while (yaw_ref < -M_PI) yaw_ref += 2.0 * M_PI;
  }

  auto new_state = discrete_state->get_mutable_value(state_index_);
  new_state[0] = x_ref;
  new_state[1] = y_ref;
  new_state[2] = z_ref;
  new_state[3] = yaw_ref;
  new_state[4] = landing_flag;
  new_state[5] = landing_x;
  new_state[6] = landing_y;

  return drake::systems::EventStatus::Succeeded();
}

void ReferenceCommand::CalcReferenceOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& state = context.get_discrete_state(state_index_).value();
  output->SetAtIndex(0, state[0]);
  output->SetAtIndex(1, state[1]);
  output->SetAtIndex(2, state[2]);
  output->SetAtIndex(3, state[3]);
  output->SetAtIndex(4, state[4]);
}

}  // namespace simulation
}  // namespace quadcopter
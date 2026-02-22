#include "reference_processor.h"

namespace quadcopter {
namespace simulation {

ReferenceProcessor::ReferenceProcessor() {
  raw_reference_input_port_index_ =
      this->DeclareVectorInputPort("raw_reference",
                                   drake::systems::BasicVector<double>(5))
          .get_index();

  vision_input_port_index_ =
      this->DeclareVectorInputPort("vision_data",
                                   drake::systems::BasicVector<double>(3))
          .get_index();

  state_estimate_input_port_index_ =
      this->DeclareVectorInputPort("state_estimate",
                                   drake::systems::BasicVector<double>(12))
          .get_index();

  refined_reference_output_port_index_ =
      this->DeclareVectorOutputPort(
              "refined_reference",
              drake::systems::BasicVector<double>(4),
              &ReferenceProcessor::CalcRefinedReference)
          .get_index();
}

const drake::systems::InputPort<double>&
ReferenceProcessor::get_raw_reference_input_port() const {
  return this->get_input_port(raw_reference_input_port_index_);
}

const drake::systems::InputPort<double>&
ReferenceProcessor::get_vision_input_port() const {
  return this->get_input_port(vision_input_port_index_);
}

const drake::systems::InputPort<double>&
ReferenceProcessor::get_state_estimate_input_port() const {
  return this->get_input_port(state_estimate_input_port_index_);
}

const drake::systems::OutputPort<double>&
ReferenceProcessor::get_refined_reference_output_port() const {
  return this->get_output_port(refined_reference_output_port_index_);
}

void ReferenceProcessor::CalcRefinedReference(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& raw_ref =
      this->get_input_port(raw_reference_input_port_index_).Eval(context);
  const auto& vision =
      this->get_input_port(vision_input_port_index_).Eval(context);
  const auto& state_est =
      this->get_input_port(state_estimate_input_port_index_).Eval(context);

  double x_ref = raw_ref[0];
  double y_ref = raw_ref[1];
  double z_ref = raw_ref[2];
  double yaw_ref = raw_ref[3];
  const double landing_flag = raw_ref[4];

  if (landing_flag > 0.5) {
    // Landing mode: references come directly from reference command block
    // (already locked to landing position and ramping z down)
    output->SetAtIndex(0, x_ref);
    output->SetAtIndex(1, y_ref);
    output->SetAtIndex(2, z_ref);
    output->SetAtIndex(3, yaw_ref);
    return;
  }

  // Normal mode: pass through references as-is.
  // Vision data is available for future enhancements such as:
  // - Position hold when no input (using vision velocities to detect drift)
  // - Velocity-based corrections
  // For now in ideal mode, direct pass-through is sufficient since
  // the controller tracks position references accurately.
  output->SetAtIndex(0, x_ref);
  output->SetAtIndex(1, y_ref);
  output->SetAtIndex(2, z_ref);
  output->SetAtIndex(3, yaw_ref);
}

}  // namespace simulation
}  // namespace quadcopter
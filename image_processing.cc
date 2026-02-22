#include "image_processing.h"

namespace quadcopter {
namespace simulation {

ImageProcessing::ImageProcessing() {
  states_input_port_index_ =
      this->DeclareVectorInputPort("airframe_states",
                                   drake::systems::BasicVector<double>(12))
          .get_index();

  vision_output_port_index_ =
      this->DeclareVectorOutputPort("vision_data",
                                    drake::systems::BasicVector<double>(3),
                                    &ImageProcessing::CalcVisionOutput)
          .get_index();
}

const drake::systems::InputPort<double>&
ImageProcessing::get_states_input_port() const {
  return this->get_input_port(states_input_port_index_);
}

const drake::systems::OutputPort<double>&
ImageProcessing::get_vision_output_port() const {
  return this->get_output_port(vision_output_port_index_);
}

void ImageProcessing::CalcVisionOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& states =
      this->get_input_port(states_input_port_index_).Eval(context);

  // Ideal: pass through true velocities and yaw
  output->SetAtIndex(0, states[3]);  // dx (true earth-frame x velocity)
  output->SetAtIndex(1, states[4]);  // dy (true earth-frame y velocity)
  output->SetAtIndex(2, states[8]);  // yaw (true heading)
}

}  // namespace simulation
}  // namespace quadcopter
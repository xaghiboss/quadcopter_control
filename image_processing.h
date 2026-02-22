#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>

namespace quadcopter {
namespace simulation {

/// Ideal image processing / optical flow system.
/// Input port 0: Airframe states (12-dimensional)
///   [x, y, z, dx, dy, dz, roll, pitch, yaw, p, q, r]
///
/// Output port 0: Vision-based data (3-dimensional)
///   [dx_vis, dy_vis, yaw_vis]
///
/// In ideal mode: outputs true dx, dy, yaw directly from airframe states.
class ImageProcessing final : public drake::systems::LeafSystem<double> {
 public:
  ImageProcessing();

  const drake::systems::InputPort<double>& get_states_input_port() const;
  const drake::systems::OutputPort<double>& get_vision_output_port() const;

 private:
  void CalcVisionOutput(const drake::systems::Context<double>& context,
                        drake::systems::BasicVector<double>* output) const;

  int states_input_port_index_{};
  int vision_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
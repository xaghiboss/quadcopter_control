#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>

namespace quadcopter {
namespace simulation {

/// Reference processor block.
/// Refines raw reference commands using vision data and state estimates.
///
/// Input port 0: Raw reference commands (5-dimensional)
///   [x_ref, y_ref, z_ref, yaw_ref, landing_flag]
/// Input port 1: Vision-based data (3-dimensional)
///   [dx_vis, dy_vis, yaw_vis]
/// Input port 2: Estimated states (12-dimensional)
///   [x_est, y_est, dx_est, dy_est, z_est, dz_est,
///    roll_est, pitch_est, yaw_est, p, q, r]
///
/// Output port 0: Refined reference value commands (4-dimensional)
///   [x_ref_final, y_ref_final, z_ref_final, yaw_ref_final]
///
/// When no user input is active and not landing, uses vision data
/// to maintain current position (zero velocity hold).
class ReferenceProcessor final : public drake::systems::LeafSystem<double> {
 public:
  ReferenceProcessor();

  const drake::systems::InputPort<double>& get_raw_reference_input_port() const;
  const drake::systems::InputPort<double>& get_vision_input_port() const;
  const drake::systems::InputPort<double>& get_state_estimate_input_port() const;

  const drake::systems::OutputPort<double>& get_refined_reference_output_port() const;

 private:
  void CalcRefinedReference(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  int raw_reference_input_port_index_{};
  int vision_input_port_index_{};
  int state_estimate_input_port_index_{};
  int refined_reference_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
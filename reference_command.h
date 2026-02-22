#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>

namespace quadcopter {
namespace simulation {

/// Reference command block.
/// Captures keyboard input and converts to reference signals.
///
/// No input ports (reads keyboard state internally via discrete update).
///
/// Output port 0: Reference commands (5-dimensional)
///   [x_ref, y_ref, z_ref, yaw_ref, landing_flag]
///
/// Key mapping:
///   W/S  → increment/decrement x_ref
///   A/D  → increment/decrement y_ref
///   Up/Down Arrow → increment/decrement z_ref
///   Q/E  → increment/decrement yaw_ref
///   L    → activate landing mode (overrides all)
///
/// Landing mode: locks x_ref and y_ref to current position,
/// ramps z_ref to zero. No other input accepted until landed.
///
/// Discrete state: [x_ref, y_ref, z_ref, yaw_ref, landing_flag,
///                   landing_x, landing_y]
class ReferenceCommand final : public drake::systems::LeafSystem<double> {
 public:
  ReferenceCommand();

  const drake::systems::InputPort<double>& get_states_input_port() const;
  const drake::systems::OutputPort<double>& get_reference_output_port() const;

  /// Sets a key press externally (for integration with input systems).
  /// Keys: 'w','s','a','d','u','j','q','e','l'
  /// 'u' = up (z+), 'j' = down (z-)
  void SetKeyPress(char key);
  void ClearKeyPress();

 private:
  drake::systems::EventStatus UpdateReferences(
      const drake::systems::Context<double>& context,
      drake::systems::DiscreteValues<double>* discrete_state) const;

  void CalcReferenceOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  static constexpr double kDt = 0.01;            // update rate
  static constexpr double kPositionStep = 0.02;  // m per update
  static constexpr double kAltitudeStep = 0.02;  // m per update
  static constexpr double kYawStep = 0.01;       // rad per update
  static constexpr double kLandingRate = 0.5;    // m/s descent rate

  int state_index_{};
  int states_input_port_index_{};
  int reference_output_port_index_{};

  // Mutable key state (set externally, read during update)
  mutable char current_key_{'0'};
};

}  // namespace simulation
}  // namespace quadcopter
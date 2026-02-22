#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>
#include <drake/common/eigen_types.h>

namespace quadcopter {
namespace simulation {

/// 6 Cascaded PID Flight Controller with X-config motor mixing.
///
/// Input port 0: Refined reference commands (4-dimensional)
///   [x_ref, y_ref, z_ref, yaw_ref]
/// Input port 1: Estimated states (12-dimensional)
///   [x_est, y_est, dx_est, dy_est, z_est, dz_est,
///    roll_est, pitch_est, yaw_est, p, q, r]
///
/// Output port 0: Motor thrust commands (4-dimensional)
///   [motor_FR, motor_FL, motor_BR, motor_BL]
class FlightController final : public drake::systems::LeafSystem<double> {
 public:
  FlightController();

  const drake::systems::InputPort<double>& get_reference_input_port() const;
  const drake::systems::InputPort<double>& get_state_estimate_input_port() const;
  const drake::systems::OutputPort<double>& get_motor_commands_output_port() const;

 private:
  struct PidGains {
    double kp;
    double ki;
    double kd;
  };

  drake::systems::EventStatus UpdateController(
      const drake::systems::Context<double>& context,
      drake::systems::DiscreteValues<double>* discrete_state) const;

  void CalcMotorOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  double ComputePid(const PidGains& gains, double error,
                    double& integrator, double& prev_error,
                    double dt) const;

  static double Clamp(double value, double min_val, double max_val);

  static constexpr double kDt = 0.005;

  static constexpr PidGains kPidX = {0.5, 0.01, 0.3};
  static constexpr PidGains kPidY = {0.5, 0.01, 0.3};
  static constexpr PidGains kPidZ = {4.0, 0.5, 2.5};
  static constexpr PidGains kPidYaw = {2.0, 0.1, 0.5};
  static constexpr PidGains kPidRoll = {6.0, 0.2, 3.0};
  static constexpr PidGains kPidPitch = {6.0, 0.2, 3.0};

  static constexpr double kMaxAngle = 0.5;
  static constexpr double kMaxThrust = 20.0;
  static constexpr double kMinThrust = 0.0;
  static constexpr double kMaxMotorThrust = 6.0;
  static constexpr double kMinMotorThrust = 0.0;
  static constexpr double kGravityCompensation = 9.81;
  static constexpr double kMass = 1.0;

  int pid_state_index_{};

  int reference_input_port_index_{};
  int state_estimate_input_port_index_{};
  int motor_commands_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
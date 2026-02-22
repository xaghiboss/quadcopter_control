#include "flight_controller.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

FlightController::FlightController() {
  // Discrete state: 6 integrators + 6 prev_errors + 4 motor outputs = 16
  pid_state_index_ =
      this->DeclareDiscreteState(Eigen::VectorXd::Zero(16));

  this->DeclarePeriodicDiscreteUpdateEvent(
      kDt, 0.0, &FlightController::UpdateController);

  reference_input_port_index_ =
      this->DeclareVectorInputPort("refined_reference",
                                   drake::systems::BasicVector<double>(4))
          .get_index();

  state_estimate_input_port_index_ =
      this->DeclareVectorInputPort("state_estimate",
                                   drake::systems::BasicVector<double>(12))
          .get_index();

  motor_commands_output_port_index_ =
      this->DeclareVectorOutputPort("motor_commands",
                                    drake::systems::BasicVector<double>(4),
                                    &FlightController::CalcMotorOutput)
          .get_index();
}

const drake::systems::InputPort<double>&
FlightController::get_reference_input_port() const {
  return this->get_input_port(reference_input_port_index_);
}

const drake::systems::InputPort<double>&
FlightController::get_state_estimate_input_port() const {
  return this->get_input_port(state_estimate_input_port_index_);
}

const drake::systems::OutputPort<double>&
FlightController::get_motor_commands_output_port() const {
  return this->get_output_port(motor_commands_output_port_index_);
}

drake::systems::EventStatus FlightController::UpdateController(
    const drake::systems::Context<double>& context,
    drake::systems::DiscreteValues<double>* discrete_state) const {
  const auto& pid = context.get_discrete_state(pid_state_index_).value();
  const auto& ref =
      this->get_input_port(reference_input_port_index_).Eval(context);
  const auto& est =
      this->get_input_port(state_estimate_input_port_index_).Eval(context);

  // Extract references
  const double x_ref = ref[0];
  const double y_ref = ref[1];
  const double z_ref = ref[2];
  const double yaw_ref = ref[3];

  // Extract estimated states
  // State estimate vector: [x, y, dx, dy, z, dz, roll, pitch, yaw, p, q, r]
  const double x_est = est[0];
  const double y_est = est[1];
  const double z_est = est[4];
  const double roll_est = est[6];
  const double pitch_est = est[7];
  const double yaw_est = est[8];

  // Copy PID state for modification
  double int_x = pid[0];
  double int_y = pid[1];
  double int_z = pid[2];
  double int_yaw = pid[3];
  double int_roll = pid[4];
  double int_pitch = pid[5];
  double prev_x = pid[6];
  double prev_y = pid[7];
  double prev_z = pid[8];
  double prev_yaw = pid[9];
  double prev_roll = pid[10];
  double prev_pitch = pid[11];

  // === OUTER LOOP: Position → Desired Angles ===

  // Position error in world frame
  const double ex_world = x_ref - x_est;
  const double ey_world = y_ref - y_est;

  // Convert world frame error to body frame using estimated yaw
  const double cos_yaw = std::cos(yaw_est);
  const double sin_yaw = std::sin(yaw_est);
  const double ex_body = cos_yaw * ex_world + sin_yaw * ey_world;
  const double ey_body = -sin_yaw * ex_world + cos_yaw * ey_world;

  // X PID → desired pitch (forward motion requires pitch down)
  double desired_pitch = ComputePid(kPidX, ex_body, int_x, prev_x, kDt);
  desired_pitch = Clamp(desired_pitch, -kMaxAngle, kMaxAngle);

  // Y PID → desired roll (lateral motion requires roll)
  double desired_roll = -ComputePid(kPidY, ey_body, int_y, prev_y, kDt);
  desired_roll = Clamp(desired_roll, -kMaxAngle, kMaxAngle);

  // === ALTITUDE CONTROLLER ===
  const double ez = z_ref - z_est;
  double thrust_cmd = ComputePid(kPidZ, ez, int_z, prev_z, kDt);
  // Add gravity compensation
  thrust_cmd += kGravityCompensation * kMass;
  thrust_cmd = Clamp(thrust_cmd, kMinThrust, kMaxThrust);

  // === YAW CONTROLLER ===
  double yaw_error = yaw_ref - yaw_est;
  // Wrap to [-pi, pi]
  while (yaw_error > M_PI) yaw_error -= 2.0 * M_PI;
  while (yaw_error < -M_PI) yaw_error += 2.0 * M_PI;
  double yaw_cmd = ComputePid(kPidYaw, yaw_error, int_yaw, prev_yaw, kDt);

  // === INNER LOOP: Desired Angles → Torque Commands ===
  const double e_roll = desired_roll - roll_est;
  double roll_cmd = ComputePid(kPidRoll, e_roll, int_roll, prev_roll, kDt);

  const double e_pitch = desired_pitch - pitch_est;
  double pitch_cmd = ComputePid(kPidPitch, e_pitch, int_pitch, prev_pitch, kDt);

  // === MOTOR MIXING (X-Configuration) ===
  // FR = thrust + yaw + pitch + roll
  // FL = thrust - yaw + pitch - roll
  // BR = thrust - yaw - pitch + roll
  // BL = thrust + yaw - pitch - roll
  const double base_thrust = thrust_cmd / 4.0;

  double motor_fr = base_thrust + yaw_cmd + pitch_cmd + roll_cmd;
  double motor_fl = base_thrust - yaw_cmd + pitch_cmd - roll_cmd;
  double motor_br = base_thrust - yaw_cmd - pitch_cmd + roll_cmd;
  double motor_bl = base_thrust + yaw_cmd - pitch_cmd - roll_cmd;

  // Clamp individual motors
  motor_fr = Clamp(motor_fr, kMinMotorThrust, kMaxMotorThrust);
  motor_fl = Clamp(motor_fl, kMinMotorThrust, kMaxMotorThrust);
  motor_br = Clamp(motor_br, kMinMotorThrust, kMaxMotorThrust);
  motor_bl = Clamp(motor_bl, kMinMotorThrust, kMaxMotorThrust);

  // Write updated state
  auto new_state = discrete_state->get_mutable_value(pid_state_index_);
  new_state[0] = int_x;
  new_state[1] = int_y;
  new_state[2] = int_z;
  new_state[3] = int_yaw;
  new_state[4] = int_roll;
  new_state[5] = int_pitch;
  new_state[6] = prev_x;
  new_state[7] = prev_y;
  new_state[8] = prev_z;
  new_state[9] = prev_yaw;
  new_state[10] = prev_roll;
  new_state[11] = prev_pitch;
  new_state[12] = motor_fr;
  new_state[13] = motor_fl;
  new_state[14] = motor_br;
  new_state[15] = motor_bl;

  return drake::systems::EventStatus::Succeeded();
}

void FlightController::CalcMotorOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& pid = context.get_discrete_state(pid_state_index_).value();
  output->SetAtIndex(0, pid[12]);  // FR
  output->SetAtIndex(1, pid[13]);  // FL
  output->SetAtIndex(2, pid[14]);  // BR
  output->SetAtIndex(3, pid[15]);  // BL
}

double FlightController::ComputePid(const PidGains& gains, double error,
                                     double& integrator, double& prev_error,
                                     double dt) const {
  integrator += error * dt;

  // Anti-windup: clamp integrator
  const double max_integral = 5.0;
  integrator = Clamp(integrator, -max_integral, max_integral);

  const double derivative = (error - prev_error) / dt;
  prev_error = error;

  return gains.kp * error + gains.ki * integrator + gains.kd * derivative;
}

double FlightController::Clamp(double value, double min_val, double max_val) {
  if (value < min_val) return min_val;
  if (value > max_val) return max_val;
  return value;
}

}  // namespace simulation
}  // namespace quadcopter
#include "airframe.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

Airframe::Airframe() {
  // 13 continuous states: [x, y, z, dx, dy, dz, qw, qx, qy, qz, p, q, r]
  this->DeclareContinuousState(13);

  thrust_input_port_index_ =
      this->DeclareVectorInputPort("thrust_commands",
                                   drake::systems::BasicVector<double>(4))
          .get_index();

  environment_input_port_index_ =
      this->DeclareVectorInputPort("environment_signal",
                                   drake::systems::BasicVector<double>(4))
          .get_index();

  // Declare output with no direct feedthrough from any input port.
  // The output depends on the continuous state, not directly on inputs.
  // This breaks the algebraic loop between airframe and environment.
  states_output_port_index_ =
      this->DeclareVectorOutputPort("airframe_states",
                                    drake::systems::BasicVector<double>(12),
                                    &Airframe::CalcStatesOutput,
                                    {this->xc_ticket()})
          .get_index();
}

const drake::systems::InputPort<double>&
Airframe::get_thrust_input_port() const {
  return this->get_input_port(thrust_input_port_index_);
}

const drake::systems::InputPort<double>&
Airframe::get_environment_input_port() const {
  return this->get_input_port(environment_input_port_index_);
}

const drake::systems::OutputPort<double>&
Airframe::get_states_output_port() const {
  return this->get_output_port(states_output_port_index_);
}

void Airframe::DoCalcTimeDerivatives(
    const drake::systems::Context<double>& context,
    drake::systems::ContinuousState<double>* derivatives) const {
  const auto& state = context.get_continuous_state_vector();
  const double dx = state[3];
  const double dy = state[4];
  const double dz = state[5];
  const double qw = state[6];
  const double qx = state[7];
  const double qy = state[8];
  const double qz = state[9];
  const double p = state[10];
  const double q = state[11];
  const double r = state[12];

  const auto& thrust_cmds =
      this->get_input_port(thrust_input_port_index_).Eval(context);
  const auto& env_signal =
      this->get_input_port(environment_input_port_index_).Eval(context);

  const double f1 = thrust_cmds[0];  // front right
  const double f2 = thrust_cmds[1];  // front left
  const double f3 = thrust_cmds[2];  // back right
  const double f4 = thrust_cmds[3];  // back left

  const Eigen::Vector3d gravity(env_signal[0], env_signal[1], env_signal[2]);

  const double total_thrust = f1 + f2 + f3 + f4;

  // Torques from X-configuration
  const double arm_component = kArmLength * std::sqrt(2.0) / 2.0;
  const double tau_roll = arm_component * (-f1 + f2 - f3 + f4);
  const double tau_pitch = arm_component * (f1 + f2 - f3 - f4);
  const double tau_yaw = kThrustToTorqueRatio * (f1 - f2 - f3 + f4);

  // Rotation matrix: body to earth frame
  const Eigen::Matrix3d R_be = QuaternionToRotationMatrix(qw, qx, qy, qz);

  // Translational dynamics (earth frame)
  const Eigen::Vector3d thrust_body(0.0, 0.0, total_thrust);
  const Eigen::Vector3d thrust_earth = R_be * thrust_body;
  const Eigen::Vector3d accel_earth = thrust_earth / kMass + gravity;

  // Rotational dynamics (body frame)
  // I * omega_dot = tau - omega x (I * omega)
  const Eigen::Vector3d omega(p, q, r);
  const Eigen::Vector3d tau(tau_roll, tau_pitch, tau_yaw);
  const Eigen::Vector3d I_omega(kIxx * p, kIyy * q, kIzz * r);
  const Eigen::Vector3d omega_cross_I_omega = omega.cross(I_omega);

  const double dp = (tau[0] - omega_cross_I_omega[0]) / kIxx;
  const double dq = (tau[1] - omega_cross_I_omega[1]) / kIyy;
  const double dr = (tau[2] - omega_cross_I_omega[2]) / kIzz;

  // Quaternion kinematics
  // q_dot = 0.5 * q * omega_quat
  const double dqw = 0.5 * (-qx * p - qy * q - qz * r);
  const double dqx = 0.5 * (qw * p + qy * r - qz * q);
  const double dqy = 0.5 * (qw * q + qz * p - qx * r);
  const double dqz = 0.5 * (qw * r + qx * q - qy * p);

  auto& deriv = derivatives->get_mutable_vector();
  deriv[0] = dx;
  deriv[1] = dy;
  deriv[2] = dz;
  deriv[3] = accel_earth[0];
  deriv[4] = accel_earth[1];
  deriv[5] = accel_earth[2];
  deriv[6] = dqw;
  deriv[7] = dqx;
  deriv[8] = dqy;
  deriv[9] = dqz;
  deriv[10] = dp;
  deriv[11] = dq;
  deriv[12] = dr;
}

void Airframe::CalcStatesOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& state = context.get_continuous_state_vector();

  // Position and velocity pass through directly
  output->SetAtIndex(0, state[0]);   // x
  output->SetAtIndex(1, state[1]);   // y
  output->SetAtIndex(2, state[2]);   // z
  output->SetAtIndex(3, state[3]);   // dx
  output->SetAtIndex(4, state[4]);   // dy
  output->SetAtIndex(5, state[5]);   // dz

  // Convert quaternion to Euler angles
  const Eigen::Vector3d euler =
      QuaternionToEuler(state[6], state[7], state[8], state[9]);
  output->SetAtIndex(6, euler[0]);   // roll
  output->SetAtIndex(7, euler[1]);   // pitch
  output->SetAtIndex(8, euler[2]);   // yaw

  // Angular rates pass through
  output->SetAtIndex(9, state[10]);  // p
  output->SetAtIndex(10, state[11]); // q
  output->SetAtIndex(11, state[12]); // r
}

Eigen::Vector3d Airframe::QuaternionToEuler(double qw, double qx, double qy,
                                             double qz) const {
  // ZYX Tait-Bryan convention
  const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
  const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
  const double roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (qw * qy - qz * qx);
  double pitch;
  if (std::abs(sinp) >= 1.0) {
    pitch = std::copysign(M_PI / 2.0, sinp);
  } else {
    pitch = std::asin(sinp);
  }

  const double siny_cosp = 2.0 * (qw * qz + qx * qy);
  const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);

  return Eigen::Vector3d(roll, pitch, yaw);
}

Eigen::Matrix3d Airframe::QuaternionToRotationMatrix(double qw, double qx,
                                                      double qy,
                                                      double qz) const {
  Eigen::Matrix3d R;

  R(0, 0) = 1.0 - 2.0 * (qy * qy + qz * qz);
  R(0, 1) = 2.0 * (qx * qy - qw * qz);
  R(0, 2) = 2.0 * (qx * qz + qw * qy);

  R(1, 0) = 2.0 * (qx * qy + qw * qz);
  R(1, 1) = 1.0 - 2.0 * (qx * qx + qz * qz);
  R(1, 2) = 2.0 * (qy * qz - qw * qx);

  R(2, 0) = 2.0 * (qx * qz - qw * qy);
  R(2, 1) = 2.0 * (qy * qz + qw * qx);
  R(2, 2) = 1.0 - 2.0 * (qx * qx + qy * qy);

  return R;
}

}  // namespace simulation
}  // namespace quadcopter
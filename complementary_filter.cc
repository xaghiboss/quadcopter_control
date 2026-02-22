#include "complementary_filter.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

ComplementaryFilter::ComplementaryFilter() {
  this->DeclareContinuousState(3);

  imu_input_port_index_ =
      this->DeclareVectorInputPort("processed_imu",
                                   drake::systems::BasicVector<double>(6))
          .get_index();

  yaw_vis_input_port_index_ =
      this->DeclareVectorInputPort("yaw_vis",
                                   drake::systems::BasicVector<double>(1))
          .get_index();

  valid_vis_flag_input_port_index_ =
      this->DeclareVectorInputPort("valid_vis_flag",
                                   drake::systems::BasicVector<double>(1))
          .get_index();

  // Output depends on continuous state and imu input (for p, q, r pass-through).
  orientation_output_port_index_ =
      this->DeclareVectorOutputPort(
              "orientation_estimate",
              drake::systems::BasicVector<double>(6),
              &ComplementaryFilter::CalcOrientationOutput,
              {this->xc_ticket(),
               this->input_port_ticket(
                   drake::systems::InputPortIndex(imu_input_port_index_))})
          .get_index();
}

const drake::systems::InputPort<double>&
ComplementaryFilter::get_imu_input_port() const {
  return this->get_input_port(imu_input_port_index_);
}

const drake::systems::InputPort<double>&
ComplementaryFilter::get_yaw_vis_input_port() const {
  return this->get_input_port(yaw_vis_input_port_index_);
}

const drake::systems::InputPort<double>&
ComplementaryFilter::get_valid_vis_flag_input_port() const {
  return this->get_input_port(valid_vis_flag_input_port_index_);
}

const drake::systems::OutputPort<double>&
ComplementaryFilter::get_orientation_output_port() const {
  return this->get_output_port(orientation_output_port_index_);
}

void ComplementaryFilter::DoCalcTimeDerivatives(
    const drake::systems::Context<double>& context,
    drake::systems::ContinuousState<double>* derivatives) const {
  const auto& filter_state = context.get_continuous_state_vector();
  const double roll_est = filter_state[0];
  const double pitch_est = filter_state[1];
  const double yaw_est = filter_state[2];

  const auto& imu =
      this->get_input_port(imu_input_port_index_).Eval(context);
  const auto& yaw_vis =
      this->get_input_port(yaw_vis_input_port_index_).Eval(context);
  const auto& vis_flag =
      this->get_input_port(valid_vis_flag_input_port_index_).Eval(context);

  const double ax = imu[0];
  const double ay = imu[1];
  const double az = imu[2];
  const double p = imu[3];
  const double q = imu[4];
  const double r = imu[5];

  const double accel_roll = std::atan2(ay, az);
  const double accel_pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));

  const double sr = std::sin(roll_est);
  const double cr = std::cos(roll_est);
  const double tp = std::tan(pitch_est);
  const double cp = std::cos(pitch_est);

  const double roll_rate = p + sr * tp * q + cr * tp * r;
  const double pitch_rate = cr * q - sr * r;
  const double yaw_rate = (sr / cp) * q + (cr / cp) * r;

  const double correction_gain = (1.0 - kAlpha) * 10.0;

  const double droll = roll_rate + correction_gain * (accel_roll - roll_est);
  const double dpitch = pitch_rate + correction_gain * (accel_pitch - pitch_est);

  double dyaw = yaw_rate;
  if (vis_flag[0] > 0.5) {
    double yaw_error = yaw_vis[0] - yaw_est;
    while (yaw_error > M_PI) yaw_error -= 2.0 * M_PI;
    while (yaw_error < -M_PI) yaw_error += 2.0 * M_PI;
    dyaw += kYawCorrectionGain * yaw_error;
  }

  auto& deriv = derivatives->get_mutable_vector();
  deriv[0] = droll;
  deriv[1] = dpitch;
  deriv[2] = dyaw;
}

void ComplementaryFilter::CalcOrientationOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& filter_state = context.get_continuous_state_vector();
  const auto& imu =
      this->get_input_port(imu_input_port_index_).Eval(context);

  output->SetAtIndex(0, filter_state[0]);
  output->SetAtIndex(1, filter_state[1]);
  output->SetAtIndex(2, filter_state[2]);
  output->SetAtIndex(3, imu[3]);
  output->SetAtIndex(4, imu[4]);
  output->SetAtIndex(5, imu[5]);
}

}  // namespace simulation
}  // namespace quadcopter
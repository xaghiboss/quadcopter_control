#include "xy_estimator.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

XyEstimator::XyEstimator() {
  kf_state_index_ =
      this->DeclareDiscreteState(Eigen::VectorXd::Zero(20));

  this->DeclarePeriodicDiscreteUpdateEvent(
      kDt, 0.0, &XyEstimator::UpdateKalmanFilter);

  imu_input_port_index_ =
      this->DeclareVectorInputPort("processed_imu",
                                   drake::systems::BasicVector<double>(6))
          .get_index();

  altitude_input_port_index_ =
      this->DeclareVectorInputPort("altitude_estimate",
                                   drake::systems::BasicVector<double>(2))
          .get_index();

  orientation_input_port_index_ =
      this->DeclareVectorInputPort("orientation_estimate",
                                   drake::systems::BasicVector<double>(6))
          .get_index();

  xy_vision_input_port_index_ =
      this->DeclareVectorInputPort("xy_vision",
                                   drake::systems::BasicVector<double>(2))
          .get_index();

  // Output depends ONLY on discrete state, not on any input port.
  // This breaks the algebraic loop between xy and altitude estimators.
  xy_output_port_index_ =
      this->DeclareVectorOutputPort("xy_estimate",
                                    drake::systems::BasicVector<double>(4),
                                    &XyEstimator::CalcXyOutput,
                                    {this->xd_ticket()})
          .get_index();
}

const drake::systems::InputPort<double>&
XyEstimator::get_imu_input_port() const {
  return this->get_input_port(imu_input_port_index_);
}

const drake::systems::InputPort<double>&
XyEstimator::get_altitude_input_port() const {
  return this->get_input_port(altitude_input_port_index_);
}

const drake::systems::InputPort<double>&
XyEstimator::get_orientation_input_port() const {
  return this->get_input_port(orientation_input_port_index_);
}

const drake::systems::InputPort<double>&
XyEstimator::get_xy_vision_input_port() const {
  return this->get_input_port(xy_vision_input_port_index_);
}

const drake::systems::OutputPort<double>&
XyEstimator::get_xy_output_port() const {
  return this->get_output_port(xy_output_port_index_);
}

drake::systems::EventStatus XyEstimator::UpdateKalmanFilter(
    const drake::systems::Context<double>& context,
    drake::systems::DiscreteValues<double>* discrete_state) const {
  const auto& kf = context.get_discrete_state(kf_state_index_).value();

  double x_est = kf[0];
  double y_est = kf[1];
  double dx_est = kf[2];
  double dy_est = kf[3];

  Eigen::Matrix4d P;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      P(i, j) = kf[4 + i * 4 + j];
    }
  }

  if (P.norm() == 0.0) {
    P = Eigen::Matrix4d::Identity();
  }

  const auto& imu =
      this->get_input_port(imu_input_port_index_).Eval(context);
  const auto& orientation =
      this->get_input_port(orientation_input_port_index_).Eval(context);
  const auto& xy_vis =
      this->get_input_port(xy_vision_input_port_index_).Eval(context);

  const Eigen::Vector2d accel_xy =
      ComputeHorizontalAcceleration(imu, orientation);

  Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
  F(0, 2) = kDt;
  F(1, 3) = kDt;

  Eigen::Matrix<double, 4, 2> G;
  G << 0.5 * kDt * kDt, 0.0,
       0.0, 0.5 * kDt * kDt,
       kDt, 0.0,
       0.0, kDt;

  Eigen::Vector4d x_pred;
  x_pred[0] = x_est + dx_est * kDt + 0.5 * accel_xy[0] * kDt * kDt;
  x_pred[1] = y_est + dy_est * kDt + 0.5 * accel_xy[1] * kDt * kDt;
  x_pred[2] = dx_est + accel_xy[0] * kDt;
  x_pred[3] = dy_est + accel_xy[1] * kDt;

  Eigen::Matrix2d Q_accel =
      Eigen::Matrix2d::Identity() * kProcessNoiseAccel;
  Eigen::Matrix4d Q = G * Q_accel * G.transpose();

  Eigen::Matrix4d P_pred = F * P * F.transpose() + Q;

  Eigen::Matrix<double, 2, 4> H;
  H << 0, 0, 1, 0,
       0, 0, 0, 1;

  Eigen::Matrix2d R =
      Eigen::Matrix2d::Identity() * kMeasurementNoiseVision;

  Eigen::Vector2d z_meas(xy_vis[0], xy_vis[1]);
  Eigen::Vector2d innovation = z_meas - H * x_pred;

  Eigen::Matrix2d S = H * P_pred * H.transpose() + R;

  Eigen::Matrix<double, 4, 2> K = P_pred * H.transpose() * S.inverse();

  Eigen::Vector4d x_upd = x_pred + K * innovation;

  Eigen::Matrix4d I4 = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d P_upd = (I4 - K * H) * P_pred;

  auto new_state = discrete_state->get_mutable_value(kf_state_index_);
  new_state[0] = x_upd[0];
  new_state[1] = x_upd[1];
  new_state[2] = x_upd[2];
  new_state[3] = x_upd[3];

  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      new_state[4 + i * 4 + j] = P_upd(i, j);
    }
  }

  return drake::systems::EventStatus::Succeeded();
}

void XyEstimator::CalcXyOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& kf = context.get_discrete_state(kf_state_index_).value();
  output->SetAtIndex(0, kf[0]);
  output->SetAtIndex(1, kf[1]);
  output->SetAtIndex(2, kf[2]);
  output->SetAtIndex(3, kf[3]);
}

Eigen::Vector2d XyEstimator::ComputeHorizontalAcceleration(
    const Eigen::VectorXd& imu,
    const Eigen::VectorXd& orientation) const {
  const double roll = orientation[0];
  const double pitch = orientation[1];
  const double yaw = orientation[2];

  const double ax = imu[0];
  const double ay = imu[1];
  const double az = imu[2];

  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);

  const double ax_earth = (cy * cp) * ax +
                           (cy * sp * sr - sy * cr) * ay +
                           (cy * sp * cr + sy * sr) * az;

  const double ay_earth = (sy * cp) * ax +
                           (sy * sp * sr + cy * cr) * ay +
                           (sy * sp * cr - cy * sr) * az;

  return Eigen::Vector2d(ax_earth, ay_earth);
}

}  // namespace simulation
}  // namespace quadcopter
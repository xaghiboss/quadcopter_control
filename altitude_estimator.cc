#include "altitude_estimator.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

AltitudeEstimator::AltitudeEstimator() {
  kf_state_index_ =
      this->DeclareDiscreteState(Eigen::VectorXd::Zero(6));

  this->DeclarePeriodicDiscreteUpdateEvent(
      kDt, 0.0, &AltitudeEstimator::UpdateKalmanFilter);

  imu_input_port_index_ =
      this->DeclareVectorInputPort("processed_imu",
                                   drake::systems::BasicVector<double>(6))
          .get_index();

  sonar_input_port_index_ =
      this->DeclareVectorInputPort("sonar_data",
                                   drake::systems::BasicVector<double>(1))
          .get_index();

  barometer_input_port_index_ =
      this->DeclareVectorInputPort("barometer_data",
                                   drake::systems::BasicVector<double>(1))
          .get_index();

  xy_velocity_input_port_index_ =
      this->DeclareVectorInputPort("xy_velocity",
                                   drake::systems::BasicVector<double>(2))
          .get_index();

  orientation_input_port_index_ =
      this->DeclareVectorInputPort("orientation_estimate",
                                   drake::systems::BasicVector<double>(6))
          .get_index();

  // Output depends ONLY on discrete state, not on any input port.
  // This breaks the algebraic loop between altitude and xy estimators.
  altitude_output_port_index_ =
      this->DeclareVectorOutputPort("altitude_estimate",
                                    drake::systems::BasicVector<double>(2),
                                    &AltitudeEstimator::CalcAltitudeOutput,
                                    {this->xd_ticket()})
          .get_index();
}

const drake::systems::InputPort<double>&
AltitudeEstimator::get_imu_input_port() const {
  return this->get_input_port(imu_input_port_index_);
}

const drake::systems::InputPort<double>&
AltitudeEstimator::get_sonar_input_port() const {
  return this->get_input_port(sonar_input_port_index_);
}

const drake::systems::InputPort<double>&
AltitudeEstimator::get_barometer_input_port() const {
  return this->get_input_port(barometer_input_port_index_);
}

const drake::systems::InputPort<double>&
AltitudeEstimator::get_xy_velocity_input_port() const {
  return this->get_input_port(xy_velocity_input_port_index_);
}

const drake::systems::InputPort<double>&
AltitudeEstimator::get_orientation_input_port() const {
  return this->get_input_port(orientation_input_port_index_);
}

const drake::systems::OutputPort<double>&
AltitudeEstimator::get_altitude_output_port() const {
  return this->get_output_port(altitude_output_port_index_);
}

drake::systems::EventStatus AltitudeEstimator::UpdateKalmanFilter(
    const drake::systems::Context<double>& context,
    drake::systems::DiscreteValues<double>* discrete_state) const {
  const auto& kf = context.get_discrete_state(kf_state_index_).value();
  double z_est = kf[0];
  double dz_est = kf[1];
  double P00 = kf[2];
  double P01 = kf[3];
  double P10 = kf[4];
  double P11 = kf[5];

  if (P00 == 0.0 && P11 == 0.0) {
    P00 = 1.0;
    P11 = 1.0;
  }

  const auto& imu =
      this->get_input_port(imu_input_port_index_).Eval(context);
  const auto& sonar =
      this->get_input_port(sonar_input_port_index_).Eval(context);
  const auto& baro =
      this->get_input_port(barometer_input_port_index_).Eval(context);
  const auto& orientation =
      this->get_input_port(orientation_input_port_index_).Eval(context);

  const double ddz = ComputeVerticalAcceleration(imu, orientation);

  // Prediction
  const double z_pred = z_est + dz_est * kDt + 0.5 * ddz * kDt * kDt;
  const double dz_pred = dz_est + ddz * kDt;

  const double g0 = 0.5 * kDt * kDt;
  const double g1 = kDt;

  const double F00 = 1.0, F01 = kDt, F10 = 0.0, F11 = 1.0;

  const double FP00 = F00 * P00 + F01 * P10;
  const double FP01 = F00 * P01 + F01 * P11;
  const double FP10 = F10 * P00 + F11 * P10;
  const double FP11 = F10 * P01 + F11 * P11;

  double Pp00 = FP00 * F00 + FP01 * F01 + g0 * g0 * kProcessNoiseAccel;
  double Pp01 = FP00 * F10 + FP01 * F11 + g0 * g1 * kProcessNoiseAccel;
  double Pp10 = FP10 * F00 + FP11 * F01 + g1 * g0 * kProcessNoiseAccel;
  double Pp11 = FP10 * F10 + FP11 * F11 + g1 * g1 * kProcessNoiseAccel;

  const double sonar_alt = sonar[0];
  const double baro_alt = PressureDeltaToAltitude(baro[0]);

  if (!IsOutlier(sonar_alt, baro_alt, z_pred)) {
    const double S_sonar = Pp00 + kMeasurementNoiseSonar;
    const double K0_sonar = Pp00 / S_sonar;
    const double K1_sonar = Pp10 / S_sonar;

    const double innovation_sonar = sonar_alt - z_pred;

    const double z_upd = z_pred + K0_sonar * innovation_sonar;
    const double dz_upd = dz_pred + K1_sonar * innovation_sonar;

    Pp00 = (1.0 - K0_sonar) * Pp00;
    Pp01 = (1.0 - K0_sonar) * Pp01;
    Pp10 = Pp10 - K1_sonar * Pp00;
    Pp11 = Pp11 - K1_sonar * Pp01;

    const double S_baro = Pp00 + kMeasurementNoiseBaro;
    const double K0_baro = Pp00 / S_baro;
    const double K1_baro = Pp10 / S_baro;

    const double innovation_baro = baro_alt - z_upd;

    z_est = z_upd + K0_baro * innovation_baro;
    dz_est = dz_upd + K1_baro * innovation_baro;

    Pp00 = (1.0 - K0_baro) * Pp00;
    Pp01 = (1.0 - K0_baro) * Pp01;
    Pp10 = Pp10 - K1_baro * Pp00;
    Pp11 = Pp11 - K1_baro * Pp01;
  } else {
    z_est = z_pred;
    dz_est = dz_pred;
  }

  auto new_state = discrete_state->get_mutable_value(kf_state_index_);
  new_state[0] = z_est;
  new_state[1] = dz_est;
  new_state[2] = Pp00;
  new_state[3] = Pp01;
  new_state[4] = Pp10;
  new_state[5] = Pp11;

  return drake::systems::EventStatus::Succeeded();
}

void AltitudeEstimator::CalcAltitudeOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& kf = context.get_discrete_state(kf_state_index_).value();
  output->SetAtIndex(0, kf[0]);
  output->SetAtIndex(1, kf[1]);
}

double AltitudeEstimator::ComputeVerticalAcceleration(
    const Eigen::VectorXd& imu,
    const Eigen::VectorXd& orientation) const {
  const double roll = orientation[0];
  const double pitch = orientation[1];

  const double ax = imu[0];
  const double ay = imu[1];
  const double az = imu[2];

  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);

  const double az_earth = -sp * ax + cp * sr * ay + cp * cr * az;

  return az_earth - kGravity;
}

double AltitudeEstimator::PressureDeltaToAltitude(
    double pressure_delta) const {
  return pressure_delta * kPrsToAltGain;
}

bool AltitudeEstimator::IsOutlier(double sonar_alt, double baro_alt,
                                   double current_z_est) const {
  const bool sonar_outlier =
      std::abs(sonar_alt - current_z_est) > kOutlierThreshold;
  const bool baro_outlier =
      std::abs(baro_alt - current_z_est) > kOutlierThreshold;
  return sonar_outlier && baro_outlier;
}

}  // namespace simulation
}  // namespace quadcopter
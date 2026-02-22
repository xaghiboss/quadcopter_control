#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>
#include <drake/common/eigen_types.h>

namespace quadcopter {
namespace simulation {

/// Altitude estimator using a Kalman filter.
/// Fuses vertical acceleration (from IMU, DCM-rotated, gravity-removed),
/// sonar altitude, and barometric altitude.
///
/// Input port 0: Processed IMU data (6-dimensional)
/// Input port 1: Sonar altitude (1-dimensional)
/// Input port 2: Barometer pressure delta (1-dimensional)
/// Input port 3: XY estimator velocity data (2-dimensional) [dx_est, dy_est]
/// Input port 4: Orientation estimate (6-dimensional)
///
/// Output port 0: Altitude estimate (2-dimensional)
///   [z_est, dz_est]
///
/// State: [z_est, dz_est] (Kalman filter state)
/// Covariance stored as discrete state: [P00, P01, P10, P11]
class AltitudeEstimator final : public drake::systems::LeafSystem<double> {
 public:
  AltitudeEstimator();

  const drake::systems::InputPort<double>& get_imu_input_port() const;
  const drake::systems::InputPort<double>& get_sonar_input_port() const;
  const drake::systems::InputPort<double>& get_barometer_input_port() const;
  const drake::systems::InputPort<double>& get_xy_velocity_input_port() const;
  const drake::systems::InputPort<double>& get_orientation_input_port() const;

  const drake::systems::OutputPort<double>& get_altitude_output_port() const;

 private:
  drake::systems::EventStatus UpdateKalmanFilter(
      const drake::systems::Context<double>& context,
      drake::systems::DiscreteValues<double>* discrete_state) const;

  void CalcAltitudeOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  double ComputeVerticalAcceleration(
      const Eigen::VectorXd& imu,
      const Eigen::VectorXd& orientation) const;

  double PressureDeltaToAltitude(double pressure_delta) const;

  bool IsOutlier(double sonar_alt, double baro_alt,
                 double current_z_est) const;

  static constexpr double kDt = 0.01;
  static constexpr double kProcessNoiseAccel = 0.1;
  static constexpr double kMeasurementNoiseSonar = 0.01;
  static constexpr double kMeasurementNoiseBaro = 0.1;
  static constexpr double kOutlierThreshold = 2.0;
  static constexpr double kGravity = 9.81;
  static constexpr double kPrsToAltGain = -8.43e-5;

  int kf_state_index_{};

  int imu_input_port_index_{};
  int sonar_input_port_index_{};
  int barometer_input_port_index_{};
  int xy_velocity_input_port_index_{};
  int orientation_input_port_index_{};
  int altitude_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
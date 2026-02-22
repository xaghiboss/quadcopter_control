#pragma once

#include <drake/systems/framework/leaf_system.h>
#include <drake/systems/framework/basic_vector.h>
#include <drake/common/eigen_types.h>

namespace quadcopter {
namespace simulation {

/// XY position and velocity estimator using a Kalman filter.
///
/// Input port 0: Processed IMU data (6-dimensional)
/// Input port 1: Altitude estimate (2-dimensional) [z_est, dz_est]
/// Input port 2: Orientation estimate (6-dimensional)
/// Input port 3: XY vision data (2-dimensional) [dx_vis, dy_vis]
///
/// Output port 0: XY estimate (4-dimensional)
///   [x_est, y_est, dx_est, dy_est]
///
/// Discrete state: [x_est, y_est, dx_est, dy_est,
///                   Px00..Px33 (16 covariance entries)]
class XyEstimator final : public drake::systems::LeafSystem<double> {
 public:
  XyEstimator();

  const drake::systems::InputPort<double>& get_imu_input_port() const;
  const drake::systems::InputPort<double>& get_altitude_input_port() const;
  const drake::systems::InputPort<double>& get_orientation_input_port() const;
  const drake::systems::InputPort<double>& get_xy_vision_input_port() const;

  const drake::systems::OutputPort<double>& get_xy_output_port() const;

 private:
  drake::systems::EventStatus UpdateKalmanFilter(
      const drake::systems::Context<double>& context,
      drake::systems::DiscreteValues<double>* discrete_state) const;

  void CalcXyOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const;

  Eigen::Vector2d ComputeHorizontalAcceleration(
      const Eigen::VectorXd& imu,
      const Eigen::VectorXd& orientation) const;

  static constexpr double kDt = 0.01;
  static constexpr double kProcessNoiseAccel = 0.1;
  static constexpr double kMeasurementNoiseVision = 0.01;

  int kf_state_index_{};

  int imu_input_port_index_{};
  int altitude_input_port_index_{};
  int orientation_input_port_index_{};
  int xy_vision_input_port_index_{};
  int xy_output_port_index_{};
};

}  // namespace simulation
}  // namespace quadcopter
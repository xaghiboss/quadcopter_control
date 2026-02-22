#include "imu_sensor.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

ImuSensor::ImuSensor() {
  states_input_port_index_ =
      this->DeclareVectorInputPort("airframe_states",
                                   drake::systems::BasicVector<double>(12))
          .get_index();

  environment_input_port_index_ =
      this->DeclareVectorInputPort("environment_signal",
                                   drake::systems::BasicVector<double>(4))
          .get_index();

  imu_output_port_index_ =
      this->DeclareVectorOutputPort("imu_data",
                                    drake::systems::BasicVector<double>(6),
                                    &ImuSensor::CalcImuOutput)
          .get_index();
}

const drake::systems::InputPort<double>&
ImuSensor::get_states_input_port() const {
  return this->get_input_port(states_input_port_index_);
}

const drake::systems::InputPort<double>&
ImuSensor::get_environment_input_port() const {
  return this->get_input_port(environment_input_port_index_);
}

const drake::systems::OutputPort<double>&
ImuSensor::get_imu_output_port() const {
  return this->get_output_port(imu_output_port_index_);
}

void ImuSensor::CalcImuOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& states =
      this->get_input_port(states_input_port_index_).Eval(context);
  const auto& env =
      this->get_input_port(environment_input_port_index_).Eval(context);

  const double roll = states[6];
  const double pitch = states[7];
  const double yaw = states[8];
  const double p = states[9];
  const double q = states[10];
  const double r = states[11];

  const Eigen::Vector3d gravity_earth(env[0], env[1], env[2]);

  // Earth-to-body rotation matrix (transpose of body-to-earth)
  const Eigen::Matrix3d R_eb = EulerToRotationMatrixTranspose(roll, pitch, yaw);

  // A real IMU measures specific force: acceleration - gravity, in body frame.
  // In ideal mode with no linear acceleration knowledge directly from states,
  // we output the negative of gravity projected into body frame.
  // This represents the accelerometer reading at hover/steady state.
  // The actual acceleration will be computed in the estimator from these
  // readings using orientation estimates.
  const Eigen::Vector3d accel_body = -R_eb * gravity_earth;

  // Gyro: true angular rates in body frame
  output->SetAtIndex(0, accel_body[0]);  // accel_x_body
  output->SetAtIndex(1, accel_body[1]);  // accel_y_body
  output->SetAtIndex(2, accel_body[2]);  // accel_z_body
  output->SetAtIndex(3, p);              // gyro_p
  output->SetAtIndex(4, q);              // gyro_q
  output->SetAtIndex(5, r);              // gyro_r
}

Eigen::Matrix3d ImuSensor::EulerToRotationMatrixTranspose(
    double roll, double pitch, double yaw) const {
  // R_body_to_earth (ZYX convention), then transpose for earth_to_body
  const double cr = std::cos(roll);
  const double sr = std::sin(roll);
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  const double cy = std::cos(yaw);
  const double sy = std::sin(yaw);

  Eigen::Matrix3d R_be;
  R_be(0, 0) = cy * cp;
  R_be(0, 1) = cy * sp * sr - sy * cr;
  R_be(0, 2) = cy * sp * cr + sy * sr;
  R_be(1, 0) = sy * cp;
  R_be(1, 1) = sy * sp * sr + cy * cr;
  R_be(1, 2) = sy * sp * cr - cy * sr;
  R_be(2, 0) = -sp;
  R_be(2, 1) = cp * sr;
  R_be(2, 2) = cp * cr;

  return R_be.transpose();  // R_earth_to_body
}

}  // namespace simulation
}  // namespace quadcopter
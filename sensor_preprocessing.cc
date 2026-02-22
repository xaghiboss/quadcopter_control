#include "sensor_preprocessing.h"

#include <cmath>

namespace quadcopter {
namespace simulation {

SensorPreprocessing::SensorPreprocessing() {
  imu_input_port_index_ =
      this->DeclareVectorInputPort("imu_data",
                                   drake::systems::BasicVector<double>(6))
          .get_index();

  vision_input_port_index_ =
      this->DeclareVectorInputPort("vision_data",
                                   drake::systems::BasicVector<double>(3))
          .get_index();

  use_vision_flag_input_port_index_ =
      this->DeclareVectorInputPort("use_vision_flag",
                                   drake::systems::BasicVector<double>(1))
          .get_index();

  processed_imu_output_port_index_ =
      this->DeclareVectorOutputPort(
              "processed_imu",
              drake::systems::BasicVector<double>(6),
              &SensorPreprocessing::CalcProcessedImuOutput)
          .get_index();

  yaw_vis_output_port_index_ =
      this->DeclareVectorOutputPort(
              "yaw_vis",
              drake::systems::BasicVector<double>(1),
              &SensorPreprocessing::CalcYawVisOutput)
          .get_index();

  valid_vis_flag_output_port_index_ =
      this->DeclareVectorOutputPort(
              "valid_vis_flag",
              drake::systems::BasicVector<double>(1),
              &SensorPreprocessing::CalcValidVisFlagOutput)
          .get_index();

  xy_vis_output_port_index_ =
      this->DeclareVectorOutputPort(
              "xy_vis",
              drake::systems::BasicVector<double>(2),
              &SensorPreprocessing::CalcXyVisOutput)
          .get_index();
}

const drake::systems::InputPort<double>&
SensorPreprocessing::get_imu_input_port() const {
  return this->get_input_port(imu_input_port_index_);
}

const drake::systems::InputPort<double>&
SensorPreprocessing::get_vision_input_port() const {
  return this->get_input_port(vision_input_port_index_);
}

const drake::systems::InputPort<double>&
SensorPreprocessing::get_use_vision_flag_input_port() const {
  return this->get_input_port(use_vision_flag_input_port_index_);
}

const drake::systems::OutputPort<double>&
SensorPreprocessing::get_processed_imu_output_port() const {
  return this->get_output_port(processed_imu_output_port_index_);
}

const drake::systems::OutputPort<double>&
SensorPreprocessing::get_yaw_vis_output_port() const {
  return this->get_output_port(yaw_vis_output_port_index_);
}

const drake::systems::OutputPort<double>&
SensorPreprocessing::get_valid_vis_flag_output_port() const {
  return this->get_output_port(valid_vis_flag_output_port_index_);
}

const drake::systems::OutputPort<double>&
SensorPreprocessing::get_xy_vis_output_port() const {
  return this->get_output_port(xy_vis_output_port_index_);
}

void SensorPreprocessing::CalcProcessedImuOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& imu =
      this->get_input_port(imu_input_port_index_).Eval(context);

  // Ideal mode: FIR on accel and IIR on gyro_r are pass-through.
  // When noise is added later, implement actual filter coefficients here.
  output->SetAtIndex(0, imu[0]);  // accel_x (FIR pass-through)
  output->SetAtIndex(1, imu[1]);  // accel_y (FIR pass-through)
  output->SetAtIndex(2, imu[2]);  // accel_z (FIR pass-through)
  output->SetAtIndex(3, imu[3]);  // gyro_p (pass-through)
  output->SetAtIndex(4, imu[4]);  // gyro_q (pass-through)
  output->SetAtIndex(5, imu[5]);  // gyro_r (IIR pass-through)
}

void SensorPreprocessing::CalcYawVisOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& vision =
      this->get_input_port(vision_input_port_index_).Eval(context);

  // yaw_vis is passed directly (index 2 of vision data)
  output->SetAtIndex(0, vision[2]);
}

void SensorPreprocessing::CalcValidVisFlagOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& vision =
      this->get_input_port(vision_input_port_index_).Eval(context);
  const auto& use_flag =
      this->get_input_port(use_vision_flag_input_port_index_).Eval(context);

  // AND gate: x_vis data is valid (non-zero magnitude) AND use_pos_vis_flag
  const double x_vis_magnitude =
      std::sqrt(vision[0] * vision[0] + vision[1] * vision[1]);
  const bool x_vis_present = true;  // In ideal mode, always present
  const bool use_vis = use_flag[0] > 0.5;

  output->SetAtIndex(0, (x_vis_present && use_vis) ? 1.0 : 0.0);
}

void SensorPreprocessing::CalcXyVisOutput(
    const drake::systems::Context<double>& context,
    drake::systems::BasicVector<double>* output) const {
  const auto& vision =
      this->get_input_port(vision_input_port_index_).Eval(context);

  // x_vis and y_vis from vision data (gated by valid flag externally)
  output->SetAtIndex(0, vision[0]);  // dx_vis
  output->SetAtIndex(1, vision[1]);  // dy_vis
}

}  // namespace simulation
}  // namespace quadcopter
#include <iostream>
#include <thread>
#include <chrono>
#include <atomic>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>

#include <drake/systems/framework/diagram_builder.h>
#include <drake/systems/analysis/simulator.h>
#include <drake/systems/framework/leaf_system.h>
#include <drake/geometry/meshcat.h>
#include <drake/geometry/shape_specification.h>
#include <drake/math/rigid_transform.h>
#include <drake/math/rotation_matrix.h>
#include <drake/common/eigen_types.h>

#include "environment.h"
#include "airframe.h"
#include "imu_sensor.h"
#include "barometer_sensor.h"
#include "sonar_sensor.h"
#include "image_processing.h"
#include "sensor_preprocessing.h"
#include "complementary_filter.h"
#include "altitude_estimator.h"
#include "xy_estimator.h"
#include "reference_command.h"
#include "reference_processor.h"
#include "flight_controller.h"

namespace quadcopter {
namespace simulation {

/// Assembles the estimated state vector from individual estimator outputs.
/// Output: [x, y, dx, dy, z, dz, roll, pitch, yaw, p, q, r]
class StateAssembler final : public drake::systems::LeafSystem<double> {
 public:
  StateAssembler() {
    xy_input_port_index_ =
        this->DeclareVectorInputPort("xy_estimate",
                                     drake::systems::BasicVector<double>(4))
            .get_index();

    altitude_input_port_index_ =
        this->DeclareVectorInputPort("altitude_estimate",
                                     drake::systems::BasicVector<double>(2))
            .get_index();

    orientation_input_port_index_ =
        this->DeclareVectorInputPort("orientation_estimate",
                                     drake::systems::BasicVector<double>(6))
            .get_index();

    state_output_port_index_ =
        this->DeclareVectorOutputPort("assembled_state",
                                      drake::systems::BasicVector<double>(12),
                                      &StateAssembler::CalcAssembledState)
            .get_index();
  }

  const drake::systems::InputPort<double>& get_xy_input_port() const {
    return this->get_input_port(xy_input_port_index_);
  }
  const drake::systems::InputPort<double>& get_altitude_input_port() const {
    return this->get_input_port(altitude_input_port_index_);
  }
  const drake::systems::InputPort<double>& get_orientation_input_port() const {
    return this->get_input_port(orientation_input_port_index_);
  }
  const drake::systems::OutputPort<double>& get_state_output_port() const {
    return this->get_output_port(state_output_port_index_);
  }

 private:
  void CalcAssembledState(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const {
    const auto& xy =
        this->get_input_port(xy_input_port_index_).Eval(context);
    const auto& alt =
        this->get_input_port(altitude_input_port_index_).Eval(context);
    const auto& orient =
        this->get_input_port(orientation_input_port_index_).Eval(context);

    output->SetAtIndex(0, xy[0]);       // x
    output->SetAtIndex(1, xy[1]);       // y
    output->SetAtIndex(2, xy[2]);       // dx
    output->SetAtIndex(3, xy[3]);       // dy
    output->SetAtIndex(4, alt[0]);      // z
    output->SetAtIndex(5, alt[1]);      // dz
    output->SetAtIndex(6, orient[0]);   // roll
    output->SetAtIndex(7, orient[1]);   // pitch
    output->SetAtIndex(8, orient[2]);   // yaw
    output->SetAtIndex(9, orient[3]);   // p
    output->SetAtIndex(10, orient[4]);  // q
    output->SetAtIndex(11, orient[5]);  // r
  }

  int xy_input_port_index_{};
  int altitude_input_port_index_{};
  int orientation_input_port_index_{};
  int state_output_port_index_{};
};

/// Extracts [dx, dy] from the XY estimator's [x, y, dx, dy] output.
class XyVelocityExtractor final : public drake::systems::LeafSystem<double> {
 public:
  XyVelocityExtractor() {
    xy_input_port_index_ =
        this->DeclareVectorInputPort("xy_estimate",
                                     drake::systems::BasicVector<double>(4))
            .get_index();

    velocity_output_port_index_ =
        this->DeclareVectorOutputPort(
                "xy_velocity",
                drake::systems::BasicVector<double>(2),
                &XyVelocityExtractor::CalcVelocityOutput)
            .get_index();
  }

  const drake::systems::InputPort<double>& get_xy_input_port() const {
    return this->get_input_port(xy_input_port_index_);
  }
  const drake::systems::OutputPort<double>& get_velocity_output_port() const {
    return this->get_output_port(velocity_output_port_index_);
  }

 private:
  void CalcVelocityOutput(
      const drake::systems::Context<double>& context,
      drake::systems::BasicVector<double>* output) const {
    const auto& xy =
        this->get_input_port(xy_input_port_index_).Eval(context);
    output->SetAtIndex(0, xy[2]);  // dx
    output->SetAtIndex(1, xy[3]);  // dy
  }

  int xy_input_port_index_{};
  int velocity_output_port_index_{};
};

/// Constant vector source — outputs a fixed vector value.
class ConstantVectorSource final : public drake::systems::LeafSystem<double> {
 public:
  explicit ConstantVectorSource(const Eigen::VectorXd& value)
      : value_(value) {
    output_port_index_ =
        this->DeclareVectorOutputPort(
                "constant_output",
                drake::systems::BasicVector<double>(value.size()),
                &ConstantVectorSource::CalcOutput)
            .get_index();
  }

  const drake::systems::OutputPort<double>& get_output_port() const {
    return this->LeafSystem<double>::get_output_port(output_port_index_);
  }

 private:
  void CalcOutput(const drake::systems::Context<double>& /*context*/,
                  drake::systems::BasicVector<double>* output) const {
    for (int i = 0; i < value_.size(); ++i) {
      output->SetAtIndex(i, value_[i]);
    }
  }

  Eigen::VectorXd value_;
  int output_port_index_{};
};

/// Non-blocking keyboard character read.
char GetKeyNonBlocking() {
  struct termios oldt, newt;
  tcgetattr(STDIN_FILENO, &oldt);
  newt = oldt;
  newt.c_lflag &= ~(ICANON | ECHO);
  tcsetattr(STDIN_FILENO, TCSANOW, &newt);

  int oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
  fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);

  char ch = '0';
  if (read(STDIN_FILENO, &ch, 1) < 0) {
    ch = '0';
  }

  tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
  fcntl(STDIN_FILENO, F_SETFL, oldf);
  return ch;
}

/// Sets up MeshCat visualization for the quadcopter.
void SetupVisualization(
    const std::shared_ptr<drake::geometry::Meshcat>& meshcat) {
  // Ground plane
  meshcat->SetObject("ground",
                     drake::geometry::Box(20.0, 20.0, 0.05),
                     drake::geometry::Rgba(0.4, 0.6, 0.4, 1.0));
  drake::math::RigidTransformd ground_pose(
      Eigen::Vector3d(0.0, 0.0, -0.025));
  meshcat->SetTransform("ground", ground_pose);

  // Quadcopter body (central hub)
  meshcat->SetObject("quad/body",
                     drake::geometry::Box(0.08, 0.08, 0.03),
                     drake::geometry::Rgba(0.2, 0.2, 0.2, 1.0));

  // Arms (X-configuration)
  const double arm_len = 0.225;
  const double arm_thickness = 0.015;
  const double diag = arm_len * std::sqrt(2.0) / 2.0;

  meshcat->SetObject("quad/arm_fr",
                     drake::geometry::Cylinder(arm_thickness / 2.0, arm_len),
                     drake::geometry::Rgba(1.0, 0.3, 0.3, 1.0));
  meshcat->SetObject("quad/arm_fl",
                     drake::geometry::Cylinder(arm_thickness / 2.0, arm_len),
                     drake::geometry::Rgba(1.0, 0.3, 0.3, 1.0));
  meshcat->SetObject("quad/arm_br",
                     drake::geometry::Cylinder(arm_thickness / 2.0, arm_len),
                     drake::geometry::Rgba(0.3, 0.3, 1.0, 1.0));
  meshcat->SetObject("quad/arm_bl",
                     drake::geometry::Cylinder(arm_thickness / 2.0, arm_len),
                     drake::geometry::Rgba(0.3, 0.3, 1.0, 1.0));

  // Motor markers
  const double motor_radius = 0.02;
  meshcat->SetObject("quad/motor_fr",
                     drake::geometry::Sphere(motor_radius),
                     drake::geometry::Rgba(1.0, 0.0, 0.0, 1.0));
  meshcat->SetObject("quad/motor_fl",
                     drake::geometry::Sphere(motor_radius),
                     drake::geometry::Rgba(1.0, 0.0, 0.0, 1.0));
  meshcat->SetObject("quad/motor_br",
                     drake::geometry::Sphere(motor_radius),
                     drake::geometry::Rgba(0.0, 0.0, 1.0, 1.0));
  meshcat->SetObject("quad/motor_bl",
                     drake::geometry::Sphere(motor_radius),
                     drake::geometry::Rgba(0.0, 0.0, 1.0, 1.0));

  // Arm transforms
  auto R_fr = drake::math::RotationMatrixd::MakeYRotation(M_PI / 2.0) *
              drake::math::RotationMatrixd::MakeZRotation(M_PI / 4.0);
  meshcat->SetTransform("quad/arm_fr",
      drake::math::RigidTransformd(R_fr,
          Eigen::Vector3d(diag / 2.0, -diag / 2.0, 0.0)));

  auto R_fl = drake::math::RotationMatrixd::MakeYRotation(M_PI / 2.0) *
              drake::math::RotationMatrixd::MakeZRotation(-M_PI / 4.0);
  meshcat->SetTransform("quad/arm_fl",
      drake::math::RigidTransformd(R_fl,
          Eigen::Vector3d(diag / 2.0, diag / 2.0, 0.0)));

  auto R_br = drake::math::RotationMatrixd::MakeYRotation(M_PI / 2.0) *
              drake::math::RotationMatrixd::MakeZRotation(3.0 * M_PI / 4.0);
  meshcat->SetTransform("quad/arm_br",
      drake::math::RigidTransformd(R_br,
          Eigen::Vector3d(-diag / 2.0, -diag / 2.0, 0.0)));

  auto R_bl = drake::math::RotationMatrixd::MakeYRotation(M_PI / 2.0) *
              drake::math::RotationMatrixd::MakeZRotation(-3.0 * M_PI / 4.0);
  meshcat->SetTransform("quad/arm_bl",
      drake::math::RigidTransformd(R_bl,
          Eigen::Vector3d(-diag / 2.0, diag / 2.0, 0.0)));

  // Motor positions
  meshcat->SetTransform("quad/motor_fr",
      drake::math::RigidTransformd(Eigen::Vector3d(diag, -diag, 0.0)));
  meshcat->SetTransform("quad/motor_fl",
      drake::math::RigidTransformd(Eigen::Vector3d(diag, diag, 0.0)));
  meshcat->SetTransform("quad/motor_br",
      drake::math::RigidTransformd(Eigen::Vector3d(-diag, -diag, 0.0)));
  meshcat->SetTransform("quad/motor_bl",
      drake::math::RigidTransformd(Eigen::Vector3d(-diag, diag, 0.0)));
}

/// Updates MeshCat visualization with current quadcopter pose.
void UpdateVisualization(
    const std::shared_ptr<drake::geometry::Meshcat>& meshcat,
    const Eigen::VectorXd& states) {
  const double x = states[0];
  const double y = states[1];
  const double z = states[2];
  const double roll = states[6];
  const double pitch = states[7];
  const double yaw = states[8];

  auto rotation = drake::math::RotationMatrixd::MakeZRotation(yaw) *
                  drake::math::RotationMatrixd::MakeYRotation(pitch) *
                  drake::math::RotationMatrixd::MakeXRotation(roll);

  drake::math::RigidTransformd quad_pose(rotation,
                                          Eigen::Vector3d(x, y, z));
  meshcat->SetTransform("quad", quad_pose);
}

}  // namespace simulation
}  // namespace quadcopter

int main() {
  using namespace quadcopter::simulation;

  std::cout << "=== Quadcopter Control Simulation ===" << std::endl;

  // --- MeshCat Visualization ---
  auto meshcat = std::make_shared<drake::geometry::Meshcat>();
  SetupVisualization(meshcat);
  std::cout << "MeshCat URL: " << meshcat->web_url() << std::endl;

  // --- Build Diagram ---
  drake::systems::DiagramBuilder<double> builder;

  // Add all systems
  auto* environment = builder.AddSystem<Environment>();
  auto* airframe = builder.AddSystem<Airframe>();
  auto* imu_sensor = builder.AddSystem<ImuSensor>();
  auto* barometer = builder.AddSystem<BarometerSensor>();
  auto* sonar = builder.AddSystem<SonarSensor>();
  auto* image_proc = builder.AddSystem<ImageProcessing>();
  auto* sensor_preproc = builder.AddSystem<SensorPreprocessing>();
  auto* comp_filter = builder.AddSystem<ComplementaryFilter>();
  auto* alt_estimator = builder.AddSystem<AltitudeEstimator>();
  auto* xy_estimator = builder.AddSystem<XyEstimator>();
  auto* xy_vel_extractor = builder.AddSystem<XyVelocityExtractor>();
  auto* state_assembler = builder.AddSystem<StateAssembler>();
  auto* ref_command = builder.AddSystem<ReferenceCommand>();
  auto* ref_processor = builder.AddSystem<ReferenceProcessor>();
  auto* flight_controller = builder.AddSystem<FlightController>();

  // Vision flag: always enabled in ideal mode
  Eigen::VectorXd vis_flag_value(1);
  vis_flag_value[0] = 1.0;
  auto* vis_flag_source =
      builder.AddSystem<ConstantVectorSource>(vis_flag_value);

  // Name systems
  environment->set_name("environment");
  airframe->set_name("airframe");
  imu_sensor->set_name("imu_sensor");
  barometer->set_name("barometer");
  sonar->set_name("sonar");
  image_proc->set_name("image_processing");
  sensor_preproc->set_name("sensor_preprocessing");
  comp_filter->set_name("complementary_filter");
  alt_estimator->set_name("altitude_estimator");
  xy_estimator->set_name("xy_estimator");
  xy_vel_extractor->set_name("xy_velocity_extractor");
  state_assembler->set_name("state_assembler");
  ref_command->set_name("reference_command");
  ref_processor->set_name("reference_processor");
  flight_controller->set_name("flight_controller");
  vis_flag_source->set_name("vision_flag_source");

  // === CONNECT THE CLOSED LOOP ===

  // Flight Controller → Airframe
  builder.Connect(flight_controller->get_motor_commands_output_port(),
                  airframe->get_thrust_input_port());

  // Airframe → Environment
  builder.Connect(airframe->get_states_output_port(),
                  environment->get_states_input_port());

  // Environment → Airframe
  builder.Connect(environment->get_environment_output_port(),
                  airframe->get_environment_input_port());

  // --- Sensors ---

  builder.Connect(airframe->get_states_output_port(),
                  imu_sensor->get_states_input_port());
  builder.Connect(environment->get_environment_output_port(),
                  imu_sensor->get_environment_input_port());
  builder.Connect(environment->get_environment_output_port(),
                  barometer->get_environment_input_port());
  builder.Connect(airframe->get_states_output_port(),
                  sonar->get_states_input_port());
  builder.Connect(airframe->get_states_output_port(),
                  image_proc->get_states_input_port());

  // --- Sensor Preprocessing ---

  builder.Connect(imu_sensor->get_imu_output_port(),
                  sensor_preproc->get_imu_input_port());
  builder.Connect(image_proc->get_vision_output_port(),
                  sensor_preproc->get_vision_input_port());
  builder.Connect(vis_flag_source->get_output_port(),
                  sensor_preproc->get_use_vision_flag_input_port());

  // --- Complementary Filter ---

  builder.Connect(sensor_preproc->get_processed_imu_output_port(),
                  comp_filter->get_imu_input_port());
  builder.Connect(sensor_preproc->get_yaw_vis_output_port(),
                  comp_filter->get_yaw_vis_input_port());
  builder.Connect(sensor_preproc->get_valid_vis_flag_output_port(),
                  comp_filter->get_valid_vis_flag_input_port());

  // --- XY Velocity Extractor ---

  builder.Connect(xy_estimator->get_xy_output_port(),
                  xy_vel_extractor->get_xy_input_port());

  // --- Altitude Estimator ---

  builder.Connect(sensor_preproc->get_processed_imu_output_port(),
                  alt_estimator->get_imu_input_port());
  builder.Connect(sonar->get_sonar_output_port(),
                  alt_estimator->get_sonar_input_port());
  builder.Connect(barometer->get_barometer_output_port(),
                  alt_estimator->get_barometer_input_port());
  builder.Connect(comp_filter->get_orientation_output_port(),
                  alt_estimator->get_orientation_input_port());
  // XY velocity (2-dim) extracted from XY estimator (4-dim)
  builder.Connect(xy_vel_extractor->get_velocity_output_port(),
                  alt_estimator->get_xy_velocity_input_port());

  // --- XY Estimator ---

  builder.Connect(sensor_preproc->get_processed_imu_output_port(),
                  xy_estimator->get_imu_input_port());
  builder.Connect(alt_estimator->get_altitude_output_port(),
                  xy_estimator->get_altitude_input_port());
  builder.Connect(comp_filter->get_orientation_output_port(),
                  xy_estimator->get_orientation_input_port());
  builder.Connect(sensor_preproc->get_xy_vis_output_port(),
                  xy_estimator->get_xy_vision_input_port());

  // --- State Assembler ---

  builder.Connect(xy_estimator->get_xy_output_port(),
                  state_assembler->get_xy_input_port());
  builder.Connect(alt_estimator->get_altitude_output_port(),
                  state_assembler->get_altitude_input_port());
  builder.Connect(comp_filter->get_orientation_output_port(),
                  state_assembler->get_orientation_input_port());

  // --- Reference Command ---

  builder.Connect(airframe->get_states_output_port(),
                  ref_command->get_states_input_port());

  // --- Reference Processor ---

  builder.Connect(ref_command->get_reference_output_port(),
                  ref_processor->get_raw_reference_input_port());
  builder.Connect(image_proc->get_vision_output_port(),
                  ref_processor->get_vision_input_port());
  builder.Connect(state_assembler->get_state_output_port(),
                  ref_processor->get_state_estimate_input_port());

  // --- Flight Controller ---

  builder.Connect(ref_processor->get_refined_reference_output_port(),
                  flight_controller->get_reference_input_port());
  builder.Connect(state_assembler->get_state_output_port(),
                  flight_controller->get_state_estimate_input_port());

  // === BUILD DIAGRAM ===
  auto diagram = builder.Build();

  // === CREATE SIMULATOR ===
  drake::systems::Simulator<double> simulator(*diagram);
  auto& context = simulator.get_mutable_context();

  // Set initial conditions for airframe
  auto& airframe_context =
      diagram->GetMutableSubsystemContext(*airframe, &context);
  auto& airframe_state =
      airframe_context.get_mutable_continuous_state_vector();

  airframe_state[0] = 0.0;   // x
  airframe_state[1] = 0.0;   // y
  airframe_state[2] = 0.05;  // z
  airframe_state[3] = 0.0;   // dx
  airframe_state[4] = 0.0;   // dy
  airframe_state[5] = 0.0;   // dz
  airframe_state[6] = 1.0;   // qw
  airframe_state[7] = 0.0;   // qx
  airframe_state[8] = 0.0;   // qy
  airframe_state[9] = 0.0;   // qz
  airframe_state[10] = 0.0;  // p
  airframe_state[11] = 0.0;  // q
  airframe_state[12] = 0.0;  // r

  simulator.set_target_realtime_rate(1.0);
  simulator.Initialize();

  // === SIMULATION LOOP ===
  std::cout << "\n--- Controls ---" << std::endl;
  std::cout << "W/S: Forward/Backward (X)" << std::endl;
  std::cout << "A/D: Left/Right (Y)" << std::endl;
  std::cout << "U/J: Up/Down (Z)" << std::endl;
  std::cout << "Q/E: Yaw Left/Right" << std::endl;
  std::cout << "L:   Land" << std::endl;
  std::cout << "X:   Quit" << std::endl;
  std::cout << "----------------\n" << std::endl;

  const double sim_dt = 0.01;
  std::atomic<bool> running{true};

  while (running) {
    char key = GetKeyNonBlocking();

    if (key == 'x' || key == 'X') {
      running = false;
      break;
    }

    // auto& ref_cmd_context =
    //     diagram->GetMutableSubsystemContext(*ref_command, &context);
    const_cast<ReferenceCommand*>(ref_command)->SetKeyPress(key);

    simulator.AdvanceTo(simulator.get_context().get_time() + sim_dt);

    const_cast<ReferenceCommand*>(ref_command)->ClearKeyPress();

    // Read airframe states for visualization
    const auto& airframe_out_context =
        diagram->GetSubsystemContext(*airframe, simulator.get_context());
    const auto& states_out =
        airframe->get_states_output_port().Eval(airframe_out_context);

    Eigen::VectorXd states_vec =
        Eigen::Map<const Eigen::VectorXd>(states_out.data(), 12);

    UpdateVisualization(meshcat, states_vec);

    // Print status every 100 steps
    static int step_count = 0;
    if (++step_count % 100 == 0) {
      std::cout << "t=" << simulator.get_context().get_time()
                << "  pos=(" << states_vec[0] << ", "
                << states_vec[1] << ", "
                << states_vec[2] << ")"
                << "  rpy=(" << states_vec[6] << ", "
                << states_vec[7] << ", "
                << states_vec[8] << ")"
                << std::endl;
    }
  }

  std::cout << "\nSimulation ended." << std::endl;
  return 0;
}
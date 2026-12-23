#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <regex>
#include <vector>

#include <gflags/gflags.h>

#include "drake/common/find_resource.h"
#include "drake/common/yaml/yaml_io.h"
#include "drake/examples/multibody/deformable/helpers/deform_sim_utils.h"
#include "drake/examples/multibody/deformable/mpm_points_sender.h"
#include "drake/examples/multibody/deformable/parameters/elastoplastic_lcm_params.h"
#include "drake/examples/multibody/deformable/parameters/elastoplastic_sim_params.h"
#include "drake/examples/multibody/deformable/parameters/mpm_params.h"
#include "drake/examples/multibody/deformable/robot_lcm_systems.h"
#include "drake/geometry/drake_visualizer.h"
#include "drake/geometry/meshcat.h"
#include "drake/geometry/meshcat_point_cloud_visualizer.h"
#include "drake/geometry/meshcat_visualizer.h"
#include "drake/geometry/meshcat_visualizer_params.h"
#include "drake/geometry/proximity_properties.h"
#include "drake/geometry/scene_graph.h"
#include "drake/lcm/drake_lcm.h"
#include "drake/lcm/lcm_messages.h"
#include "drake/lcmt_scope.hpp"
#include "drake/math/rigid_transform.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/deformable_model.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/plant/multibody_plant_config_functions.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram.h"
#include "drake/systems/framework/diagram_builder.h"
#include "drake/systems/framework/leaf_system.h"
#include "drake/systems/lcm/lcm_interface_system.h"
#include "drake/systems/lcm/lcm_publisher_system.h"
#include "drake/systems/primitives/subvector_pass_through.h"
#include "drake/visualization/visualization_config.h"
#include "drake/visualization/visualization_config_functions.h"

DEFINE_bool(write_files, true, "Enable dumping MPM data to files.");
DEFINE_double(lockstep_dt, 0.0,
              "If > 0, advance the simulation in steps of this many simulated "
              "seconds and, after each step, wait until a message on "
              "--lockstep_channel reports a utime at least as late as the "
              "step's end.  This makes closed-loop runs independent of how "
              "fast the controller computes (it emulates a controller with "
              "zero compute latency running at 1/lockstep_dt Hz).  0 = run "
              "freely, as before.");
DEFINE_string(lockstep_channel, "ELASTOPLASTIC_SC3_DEBUG",
              "LCM channel whose messages start with an int64 utime field, "
              "published once per controller update.");
DEFINE_double(lockstep_timeout, 60.0,
              "Wall-clock seconds to wait for the controller at each lockstep "
              "step before continuing anyway (with a warning).");
DEFINE_double(simulation_time, 1.5, "Desired duration of the simulation [s].");
DEFINE_double(lockstep_republish_s, 30.0,
              "With --lockstep_dt: wall-clock seconds between re-publishes of "
              "the boundary state while waiting for the controller (a guard "
              "against a dropped UDP packet).  Keep it above the controller's "
              "plan time: the controller plans again on every re-publish.");
DEFINE_double(lockstep_end_time, 0.0,
              "In lockstep mode, exit once this much sim time has passed "
              "(seconds; 0 = run forever).");
DEFINE_int32(testcase, 0, "Test Case.");
DEFINE_bool(publish_body_forces, true,
            "In lockstep mode, publish the MPM contact force on each rigid body "
            "(mean over the lockstep interval) on MPM_BODY_FORCES.");
DEFINE_string(lcm_url, "udpm://239.255.76.67:7667?ttl=0",
              "LCM URL with IP, port, and TTL settings");

using drake::geometry::AddContactMaterial;
using drake::geometry::ProximityProperties;
using drake::math::RigidTransformd;
using drake::multibody::AddMultibodyPlant;
using drake::multibody::CoulombFriction;
using drake::multibody::ModelInstanceIndex;
using drake::multibody::MultibodyPlant;
using drake::multibody::MultibodyPlantConfig;
using drake::multibody::Parser;
using drake::systems::AddActuationRecieverAndStateSenderLcm;
using drake::systems::Context;
using drake::systems::lcm::LcmPublisherSystem;
using Eigen::Quaterniond;
using Eigen::Vector3d;

namespace drake {
namespace examples {
namespace deformable {

int DoMain() {
  // Load parameters.
  ElastoPlasticSimParams sim_params =
      drake::yaml::LoadYamlFile<ElastoPlasticSimParams>(
          drake::FindResource(kRelativeParamFolder +
                              "elastoplastic_sim_params.yaml")
              .get_absolute_path_or_throw());
  ElastoPlasticLCMChannels lcm_channel_params =
      drake::yaml::LoadYamlFile<ElastoPlasticLCMChannels>(
          drake::FindResource(kRelativeParamFolder +
                              "elastoplastic_lcm_params.yaml")
              .get_absolute_path_or_throw());
  MpmParams mpm_params = drake::yaml::LoadYamlFile<MpmParams>(
      drake::FindResource(kRelativeParamFolder + "mpm_params.yaml")
          .get_absolute_path_or_throw());

  // Put together the diagram.
  systems::DiagramBuilder<double> builder;

  MultibodyPlantConfig plant_config;
  plant_config.time_step = sim_params.dt;
  plant_config.discrete_contact_approximation = "lagged";

  // Build the simulation plant.
  auto [plant, scene_graph] = AddMultibodyPlant(plant_config, &builder);
  Parser parser(&plant, &scene_graph);

  // Add the robot and environment.
  ModelInstanceIndex robot_index;
  if (sim_params.use_franka) {
    robot_index = AddFrankaToPlant(&plant, &scene_graph, true, true, true);
  } else {
    robot_index = AddGenericRobotToPlant(&plant, &scene_graph, sim_params);
  }

  AddWallsToPlant(&plant, sim_params);

  // Add the object (dough) as an MPM entity.
  AddMpmBlockToPlant(&plant, mpm_params, sim_params, FLAGS_write_files);

  plant.Finalize();

  // Set up LCM communication systems.
  drake::lcm::DrakeLcm drake_lcm(FLAGS_lcm_url);
  auto lcm =
      builder.AddSystem<drake::systems::lcm::LcmInterfaceSystem>(&drake_lcm);
  AddActuationRecieverAndStateSenderLcm(
      &builder, plant, lcm, lcm_channel_params.robot_input_channel,
      lcm_channel_params.robot_state_channel, sim_params.robot_publish_rate,
      robot_index, sim_params.publish_efforts, sim_params.actuator_delay);
  auto particle_positions_sender =
      builder.AddSystem<drake::systems::MPMPointsSender>(
          "particle_positions_sender");
  auto particle_positions_publisher =
      builder.AddSystem(LcmPublisherSystem::Make<drake::lcmt_material_points>(
          lcm_channel_params.mpm_channel, lcm,
          1.0 / sim_params.object_publish_rate));
  builder.Connect(
      plant.get_output_port(plant.deformable_model().mpm_output_port_index()),
      particle_positions_sender->get_input_port_mpm());
  builder.Connect(particle_positions_sender->get_output_port_particles(),
                  particle_positions_publisher->get_input_port());

  // Visualize with meshcat.
  auto meshcat = std::make_shared<geometry::Meshcat>();
  meshcat->SetCameraPose(sim_params.camera_pose, sim_params.camera_target);
  if (FLAGS_write_files) {
    auto meshcat_params = drake::geometry::MeshcatVisualizerParams();
    meshcat_params.show_mpm =
        drake::geometry::MeshcatVisualizerParams::ShowMpmOpt::kParticleMpm;
    auto& meshcat_visualizer =
        drake::geometry::MeshcatVisualizer<double>::AddToBuilder(
            &builder, scene_graph, meshcat, meshcat_params);
    visualization::ApplyVisualizationConfig(
        visualization::VisualizationConfig{
            .default_proximity_color = geometry::Rgba{1, 0, 0, 0.25},
            .enable_alpha_sliders = true,
        },
        &builder, nullptr, nullptr, nullptr, meshcat);

    builder.Connect(
        plant.get_output_port(plant.deformable_model().mpm_output_port_index()),
        meshcat_visualizer.mpm_input_port());
  }

  auto diagram = builder.Build();
  std::unique_ptr<Context<double>> diagram_context =
      diagram->CreateDefaultContext();

  // Draw the diagram.
  std::ignore = std::system(("mkdir -p " + kDiagramFolder).c_str());
  std::string path = kDiagramFolder + "/elastoplastic";
  std::ofstream out(path);
  out << diagram->GetGraphvizString();
  out.close();
  std::regex r(" ");
  path = std::regex_replace(path, r, "\\ ");
  std::string cmd = "dot -Tsvg " + path + " -o " + path + ".svg";
  std::ignore = std::system(cmd.c_str());
  cmd = "rm " + path;
  std::ignore = std::system(cmd.c_str());

  // Set up the simulator.
  systems::Simulator<double> simulator(*diagram, std::move(diagram_context));

  // Start with the robot at the initial position.
  auto& mutable_context = simulator.get_mutable_context();
  auto& plant_context = plant.GetMyMutableContextFromRoot(&mutable_context);
  Eigen::VectorXd q_init_robot =
      sim_params.use_franka ? kQInitFranka : sim_params.q_init_robot;
  plant.SetPositions(&plant_context, robot_index, q_init_robot);

  simulator.Initialize();
  simulator.set_target_realtime_rate(sim_params.realtime_rate);

  //   if (FLAGS_write_files) {
  //     meshcat->StartRecording();
  //     simulator.AdvanceTo(FLAGS_simulation_time);
  //     meshcat->StopRecording();
  //     meshcat->PublishRecording();
  //     std::ofstream htmlFile(kHtmlFolder + "elastoplastic.html");
  //     htmlFile << meshcat->StaticHtml();
  //     htmlFile.close();
  //   } else {
  //     simulator.AdvanceTo(FLAGS_simulation_time);
  //   }
  // Run indefinitely for simulation purposes.  Can use the shorter cutoff time
  // above for testing.
  if (FLAGS_lockstep_dt <= 0) {
    simulator.AdvanceTo(std::numeric_limits<double>::infinity());
    return 0;
  }

  // Lockstep mode.  Messages are decoded only for their utime: LCM encodes an
  // 8-byte type fingerprint and then the first field, here an int64 utime
  // (big-endian) for both the controller's message and lcmt_robot_output.
  auto decode_utime = [](const void* data, int size) -> int64_t {
    if (size < 16) return -1;
    const uint8_t* bytes = static_cast<const uint8_t*>(data) + 8;
    int64_t utime = 0;
    for (int i = 0; i < 8; i++) utime = (utime << 8) | bytes[i];
    return utime;
  };
  int64_t latest_controller_utime = -1;
  auto lockstep_sub = drake_lcm.Subscribe(
      FLAGS_lockstep_channel, [&](const void* data, int size) {
        latest_controller_utime =
            std::max(latest_controller_utime, decode_utime(data, size));
      });
  // At each step boundary, re-publish the robot state at the boundary on
  // <robot_state_channel>_LOCKSTEP, so a controller driven by that channel
  // (franka_deform_controller --lockstep) computes only at the boundaries.
  std::vector<uint8_t> latest_robot_state;
  int64_t latest_robot_state_utime = -1;
  auto robot_state_sub = drake_lcm.Subscribe(
      lcm_channel_params.robot_state_channel,
      [&](const void* data, int size) {
        const int64_t utime = decode_utime(data, size);
        if (utime < latest_robot_state_utime) return;
        latest_robot_state_utime = utime;
        const uint8_t* bytes = static_cast<const uint8_t*>(data);
        latest_robot_state.assign(bytes, bytes + size);
      });
  const std::string lockstep_state_channel =
      lcm_channel_params.robot_state_channel + "_LOCKSTEP";
  // The robot state at a boundary can be up to ~2 ms old (1 kHz publishing,
  // 10 ms plant steps), so accept anything within 5 ms of the boundary.
  const int64_t tolerance_us = 5000;
  auto seconds_since = [](std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
        .count();
  };
  for (int b = 0; b < plant.num_bodies(); b++) {
    std::cout << "MPM_BODY_FORCES body " << b << ": "
              << plant.get_body(multibody::BodyIndex(b)).name() << std::endl;
  }
  std::cout << "Lockstep mode: dt = " << FLAGS_lockstep_dt << " s, waiting on "
            << FLAGS_lockstep_channel << ", publishing "
            << lockstep_state_channel << std::endl;
  for (int step = 1;; step++) {
    const double t_target = step * FLAGS_lockstep_dt;
    if (FLAGS_lockstep_end_time > 0 &&
        t_target > FLAGS_lockstep_end_time + 1e-9) {
      std::cout << "Lockstep: reached end time " << FLAGS_lockstep_end_time
                << " s; exiting." << std::endl;
      return 0;
    }
    if (FLAGS_publish_body_forces && plant.deformable_model().ExistsMpmModel()) {
      // Advance one plant step at a time and average the MPM contact force on
      // each rigid body (the GPU MPM resets it every plant step), so the force
      // the dough exerts on the end effector can be logged (T-029).
      const auto& force_plant_context =
          plant.GetMyContextFromRoot(simulator.get_context());
      const int n_bodies = plant.num_bodies();
      std::vector<double> force_sum(3 * n_bodies, 0.0);
      int n_steps = 0;
      // Step to exact multiples of the plant step, so each AdvanceTo performs
      // exactly one discrete update.
      const int64_t k_end = std::llround(t_target / sim_params.dt);
      for (int64_t k = std::llround(simulator.get_context().get_time() /
                                    sim_params.dt) + 1;
           k <= k_end; k++) {
        simulator.AdvanceTo(k == k_end ? t_target : k * sim_params.dt);
        const auto& mpm_state = force_plant_context.template get_abstract_state<
            multibody::gmpm::GpuMpmState<multibody::gmpm::config::GpuT>>(
            plant.deformable_model().gpu_mpm_state_index());
        const auto& f = mpm_state.external_forces_host().F_Bq_W_f;
        for (int b = 0; b < n_bodies && b < static_cast<int>(f.size()); b++) {
          for (int j = 0; j < 3; j++) force_sum[3 * b + j] += f[b](j);
        }
        n_steps++;
      }
      drake::lcmt_scope msg;
      msg.utime = std::llround(t_target * 1e6);
      msg.size = 3 * n_bodies;
      msg.value.resize(msg.size);
      for (int i = 0; i < msg.size; i++)
        msg.value[i] = n_steps > 0 ? force_sum[i] / n_steps : 0.0;
      drake::lcm::Publish(&drake_lcm, "MPM_BODY_FORCES", msg);
    } else {
      simulator.AdvanceTo(t_target);
    }
    const int64_t needed_us =
        std::llround(t_target * 1e6) - tolerance_us;

    // The sim's own last robot state message may not have looped back through
    // LCM yet; wait (briefly) until the state at the boundary has arrived, so
    // the controller is not handed a stale state.
    const auto state_wait_start = std::chrono::steady_clock::now();
    while (latest_robot_state_utime < needed_us &&
           seconds_since(state_wait_start) < 1.0) {
      drake_lcm.HandleSubscriptions(1);
    }
    if (latest_robot_state.empty()) continue;
    // Wait for the controller's reply to the state actually published (its
    // utime can be a few ms before the boundary if the last robot state
    // message has not arrived).
    // Allow 10 us of slack: controllers may truncate t * 1e6 (6.243 s ->
    // 6242999 us), which otherwise never satisfies an exact match and stalls
    // the run until the timeout.
    const int64_t reply_needed_us =
        std::min(needed_us, latest_robot_state_utime) - 10;

    // Publish the boundary state, and re-publish every lockstep_republish_s
    // while waiting in case a UDP packet is dropped.
    const auto wait_start = std::chrono::steady_clock::now();
    auto last_publish = wait_start - std::chrono::hours(1);
    while (latest_controller_utime < reply_needed_us) {
      if (seconds_since(last_publish) > FLAGS_lockstep_republish_s) {
        drake_lcm.Publish(lockstep_state_channel, latest_robot_state.data(),
                          static_cast<int>(latest_robot_state.size()),
                          std::nullopt);
        last_publish = std::chrono::steady_clock::now();
      }
      drake_lcm.HandleSubscriptions(5);
      if (seconds_since(wait_start) > FLAGS_lockstep_timeout) {
        std::cout << "Lockstep: no controller update for t = " << t_target
                  << " s after " << seconds_since(wait_start)
                  << " s of waiting; continuing." << std::endl;
        break;
      }
    }
  }
}

}  // namespace deformable
}  // namespace examples
}  // namespace drake

int main(int argc, char* argv[]) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  return drake::examples::deformable::DoMain();
}

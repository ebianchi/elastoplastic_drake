#include "deform_sim_utils.h"

#include <iostream>

#include "common/find_resource.h"

#include "drake/multibody/parsing/parser.h"

namespace drake {
namespace examples {
namespace deformable {

using drake::geometry::SceneGraph;
using drake::math::RigidTransformd;
using drake::multibody::DeformableModel;
using drake::multibody::ModelInstanceIndex;
using drake::multibody::MultibodyPlant;
using drake::multibody::Parser;
using drake::multibody::gmpm::MpmConfigParams;
using Eigen::Quaterniond;
using Eigen::Vector3d;

ModelInstanceIndex AddGenericRobotToPlant(
    MultibodyPlant<double>* plant, SceneGraph<double>* scene_graph,
    const ElastoPlasticSimParams& sim_params) {
  Parser parser(plant, scene_graph);

  // Add the ground.
  parser.AddModels(sim_params.ground_model);
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("ground"));

  // Add the robot.
  ModelInstanceIndex robot_index = parser.AddModels(sim_params.robot_model)[0];
  Quaterniond robot_quat = {
      sim_params.fixed_base_robot[0], sim_params.fixed_base_robot[1],
      sim_params.fixed_base_robot[2], sim_params.fixed_base_robot[3]};
  Vector3d robot_pos = {sim_params.fixed_base_robot[4],
                        sim_params.fixed_base_robot[5],
                        sim_params.fixed_base_robot[6]};
  RigidTransformd X_WR = RigidTransformd(robot_quat, robot_pos);
  plant->WeldFrames(plant->world_frame(),
                    plant->GetFrameByName(sim_params.fixed_base_robot_frame),
                    X_WR);

  return robot_index;
}

ModelInstanceIndex AddFrankaToPlant(MultibodyPlant<double>* plant,
                                    SceneGraph<double>* scene_graph,
                                    const bool& include_ee,
                                    const bool& include_ground_and_platform,
                                    const bool& include_box) {
  Parser parser(plant, scene_graph);
  parser.SetAutoRenaming(true);

  ModelInstanceIndex franka_index = parser.AddModelsFromUrl(kFrankaModel)[0];
  RigidTransformd X_WI = RigidTransformd::Identity();
  plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("panda_link0"),
                    X_WI);

  if (include_ee) {
    parser.AddModels(FindResourceOrThrow(kEndEffectorModel));
    RigidTransformd T_EE_W =
        RigidTransformd(drake::math::RotationMatrix<double>(
                            drake::math::RollPitchYaw<double>(3.1415, 0, 0)),
                        kToolAttachmentFrame);
    plant->WeldFrames(plant->GetFrameByName("panda_link7"),
                      plant->GetFrameByName("end_effector_flange"), T_EE_W);
  }

  if (include_ground_and_platform) {
    parser.AddModels(FindResourceOrThrow(kGroundFrankaModel));
    parser.AddModels(FindResourceOrThrow(kPlatformModel));

    RigidTransformd X_F_P = RigidTransformd(kFrankaToPlatformOffset);
    RigidTransformd X_F_G_franka = RigidTransformd(kFrankaToGroundOffset);

    plant->WeldFrames(plant->GetFrameByName("panda_link0"),
                      plant->GetFrameByName("ground"), X_F_G_franka);
    plant->WeldFrames(plant->GetFrameByName("panda_link0"),
                      plant->GetFrameByName("platform"), X_F_P);
  }

  if (include_box) {
    parser.AddModels(FindResourceOrThrow(kBoxModel));
    RigidTransformd X_WB = RigidTransformd(kWorldToBoxOffset);
    plant->WeldFrames(plant->world_frame(), plant->GetFrameByName("box"), X_WB);
  }

  return franka_index;
}

void AddWallsToPlant(MultibodyPlant<double>* plant,
                     const ElastoPlasticSimParams& sim_params) {
  int i = 0;
  for (const std::vector<double>& wall : sim_params.walls) {
    DRAKE_THROW_UNLESS(wall.size() == 6);
    const Vector3d lower(wall[0], wall[1], wall[2]);
    const Vector3d upper(wall[3], wall[4], wall[5]);
    const Vector3d size = upper - lower;
    DRAKE_THROW_UNLESS((size.array() > 0).all());
    const geometry::Box box(size);
    const RigidTransformd X_WB(Vector3d(0.5 * (lower + upper)));
    const std::string name = "wall_" + std::to_string(i++);
    plant->RegisterCollisionGeometry(plant->world_body(), X_WB, box, name,
                                     multibody::CoulombFriction<double>(1, 1));
    plant->RegisterVisualGeometry(plant->world_body(), X_WB, box, name,
                                  Eigen::Vector4d(0.5, 0.5, 0.55, 0.6));
    std::cout << "Added " << name << ":";
    for (double v : wall) std::cout << " " << v;
    std::cout << std::endl;
  }
}

MpmConfigParams<multibody::gmpm::config::GpuT> MakeMpmConfig(
    const MpmParams& mpm_params, const ElastoPlasticSimParams& sim_params,
    const bool& write_files) {
  MpmConfigParams mpm_config;
  mpm_config.domain_bits = mpm_params.domain_bits;
  mpm_config.grid_block_spacing = mpm_params.grid_block_spacing;
  mpm_config.youngs_modules = mpm_params.youngs_modulus;
  mpm_config.poisson_ratio = mpm_params.poisson_ratio;
  mpm_config.particle_yield_stress = mpm_params.particle_yield_stress;
  mpm_config.particle_plasticity = mpm_params.particle_plasticity;
  mpm_config.particle_linear_corotated = mpm_params.particle_linear_corotated;
  mpm_config.density = mpm_params.density;
  mpm_config.rpic_damping = mpm_params.rpic_damping;

  mpm_config.substep_dt = sim_params.mpm_substep;
  mpm_config.write_files = write_files;
  mpm_config.contact_stiffness = mpm_params.contact_stiffness;
  mpm_config.contact_damping = mpm_params.contact_damping;
  mpm_config.contact_friction_mu = mpm_params.contact_friction_mu;
  // Seems to be a boundary condition.  111 fixes the bottom z height.
  // mpm_config.mpm_bc = 111;
  return mpm_config;
}

void AddMpmBlockToPlant(drake::multibody::MultibodyPlant<double>* plant,
                        const MpmParams& mpm_params,
                        const ElastoPlasticSimParams& sim_params,
                        const bool& write_files) {
  DeformableModel<double>& deformable_model = plant->mutable_deformable_model();
  const Eigen::Vector3d center = sim_params.q_init_object.tail<3>();
  const Eigen::Vector3d lower = center - sim_params.object_half_widths;
  const Eigen::Vector3d upper = center + sim_params.object_half_widths;
  const Eigen::Quaterniond quat(
      sim_params.q_init_object[0], sim_params.q_init_object[1],
      sim_params.q_init_object[2], sim_params.q_init_object[3]);
  const std::string& shape = sim_params.object_shape;
  const bool is_box = shape == "box";
  DRAKE_THROW_UNLESS(is_box || shape == "ellipsoid" || shape == "cylinder");
  if (is_box && quat.vec().norm() < 1e-9) {
    deformable_model.RegisterMpmParticle(
        {lower[0], lower[1], lower[2]}, {upper[0], upper[1], upper[2]},
        mpm_params.points_per_cell, mpm_params.cell_side_length);
  } else {
    // Sample the axis-aligned block as above, keep what lies inside the shape,
    // then rotate it about its center.
    using GpuT = multibody::gmpm::config::GpuT;
    const GpuT lo[3] = {GpuT(lower[0]), GpuT(lower[1]), GpuT(lower[2])};
    const GpuT hi[3] = {GpuT(upper[0]), GpuT(upper[1]), GpuT(upper[2])};
    const auto samples = multibody::gmpm::sample_particle_mpm_box(
        lo, hi, GpuT(mpm_params.points_per_cell),
        GpuT(mpm_params.cell_side_length));
    const Eigen::Matrix3d R = quat.normalized().toRotationMatrix();
    std::vector<Vector3<double>> pos;
    for (const auto& p : samples) {
      const Eigen::Vector3d q = p.template cast<double>() - center;
      Eigen::Vector3d u = q.cwiseQuotient(sim_params.object_half_widths);
      if (shape == "cylinder") u[0] = 0;
      if (!is_box && u.norm() > 1) continue;
      pos.push_back(center + R * q);
    }
    const double fill =
        is_box ? 1.0 : (shape == "cylinder" ? M_PI / 4 : M_PI / 6);
    const std::vector<Vector3<double>> vel(pos.size(),
                                           Vector3<double>::Zero());
    deformable_model.RegisterMpmParticle(
        pos, vel, fill * (upper - lower).prod() / pos.size());
  }

  deformable_model.SetMpmConfig(
      MakeMpmConfig(mpm_params, sim_params, write_files));
}

}  // namespace deformable
}  // namespace examples
}  // namespace drake

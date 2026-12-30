// T-072: simulate single strokes of the end effector on a given dough shape.
//
// Scores planner strokes with the MPM simulator itself.  For every job, the
// dough restarts from logged particle positions, at rest and free of stress
// (compare each stroke with holding still from the same start, which has the
// same error).  The end effector is a free tool of a given mass, without
// gravity, that a PD law with feedforward force moves along a reference: the
// robot model of the planner's rollouts.  Scene and material are those of
// elastoplastic.cc.
//
// Consecutive jobs of the same duration run side by side in one
// scene, on a wide table.  The copies are whole grid cells apart, so each sees
// the same grid as a single one would.
//
// Job file (text), repeated until the end of the file:
//   <particle file> <duration> <mass> <kp> <kd> <number of knots>
//   t x y z vx vy vz fx fy fz      (one line per knot; the reference is
//                                   interpolated linearly, the force is held)
// Particle file (text): one "x y z" line per particle.
// Output (binary, little endian), per job in order: int32 n, n x 3 float32
// final particle positions, int32 m, m x 3 float32 end-effector positions at
// every plant step.
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <gflags/gflags.h>

#include "drake/common/find_resource.h"
#include "drake/common/yaml/yaml_io.h"
#include "drake/examples/multibody/deformable/helpers/deform_sim_utils.h"
#include "drake/examples/multibody/deformable/parameters/elastoplastic_sim_params.h"
#include "drake/examples/multibody/deformable/parameters/mpm_params.h"
#include "drake/geometry/scene_graph.h"
#include "drake/multibody/parsing/parser.h"
#include "drake/multibody/plant/multibody_plant.h"
#include "drake/multibody/plant/multibody_plant_config_functions.h"
#include "drake/multibody/tree/prismatic_joint.h"
#include "drake/systems/analysis/simulator.h"
#include "drake/systems/framework/diagram_builder.h"

DEFINE_string(jobs, "", "Job file.");
DEFINE_string(out, "", "Output file.");
DEFINE_double(table_height, 0.1, "Height of the table under the dough [m].");
DEFINE_int32(batch, 16, "Largest number of jobs in one scene.");
DEFINE_int32(spacing, 11, "Distance between copies [grid cells].");
DEFINE_double(friction_scale, 1, "Times the contact friction of the dough.");
DEFINE_double(yield_scale, 1, "Times the yield stress of the dough.");
DEFINE_double(tip_radius, 0.0195, "Radius of the spherical tip [m].");
DEFINE_double(dough_volume, 2.16e-4, "Volume of the dough [m^3].");

namespace drake {
namespace examples {
namespace deformable {

using Eigen::Vector3d;
using Eigen::VectorXd;
using math::RigidTransformd;

struct Job {
  std::string particles;
  double duration, mass, kp, kd;
  std::vector<double> t;
  std::vector<Vector3d> x, v, f;
};

std::vector<Job> ReadJobs(const std::string& path) {
  std::ifstream in(path);
  DRAKE_THROW_UNLESS(in.good());
  std::vector<Job> jobs;
  Job job;
  int knots;
  while (in >> job.particles >> job.duration >> job.mass >> job.kp >> job.kd >>
         knots) {
    job.t.assign(knots, 0);
    job.x.assign(knots, Vector3d::Zero());
    job.v = job.f = job.x;
    for (int k = 0; k < knots; k++) {
      in >> job.t[k];
      for (auto* a : {&job.x, &job.v, &job.f}) {
        for (int j = 0; j < 3; j++) in >> (*a)[k](j);
      }
    }
    DRAKE_THROW_UNLESS(!in.fail());
    jobs.push_back(job);
  }
  return jobs;
}

std::vector<Vector3d> ReadParticles(const std::string& path) {
  std::ifstream in(path);
  std::vector<Vector3d> P;
  Vector3d p;
  while (in >> p(0) >> p(1) >> p(2)) P.push_back(p);
  DRAKE_THROW_UNLESS(!P.empty());
  return P;
}

void Write(std::ofstream* out, const std::vector<Vector3d>& points) {
  const int32_t n = points.size();
  out->write(reinterpret_cast<const char*>(&n), sizeof(n));
  for (const Vector3d& p : points) {
    const Eigen::Vector3f q = p.cast<float>();
    out->write(reinterpret_cast<const char*>(q.data()), 3 * sizeof(float));
  }
}

// Offsets of the copies from the logged place, in x and y [grid cells].
std::vector<std::pair<int, int>> Offsets(
    const std::map<std::string, std::vector<Vector3d>>& clouds, double cell,
    int domain) {
  Vector3d lo = clouds.begin()->second[0], hi = lo;
  for (const auto& [name, P] : clouds) {
    for (const Vector3d& p : P) {
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
  }
  // Room for the dough and a tool beside it.
  const double margin = 0.07, size = domain * cell;
  std::vector<std::pair<int, int>> offsets;
  for (int i = -domain; i <= domain; i += FLAGS_spacing) {
    for (int j = -domain; j <= domain; j += FLAGS_spacing) {
      const Vector3d o((i + domain % FLAGS_spacing) * cell,
                       (j + domain % FLAGS_spacing) * cell, 0);
      const Vector3d a = lo + o, b = hi + o;
      if (a.head(2).minCoeff() > margin && b.head(2).maxCoeff() < size - margin) {
        offsets.emplace_back(i + domain % FLAGS_spacing,
                             j + domain % FLAGS_spacing);
      }
    }
  }
  DRAKE_THROW_UNLESS(!offsets.empty());
  return offsets;
}

void Run(const std::vector<Job>& jobs,
         const std::map<std::string, std::vector<Vector3d>>& clouds,
         const std::vector<std::pair<int, int>>& offsets, double cell,
         const ElastoPlasticSimParams& sim_params, const MpmParams& mpm_params,
         std::ofstream* out) {
  const int n = jobs.size();
  const size_t n_particles = clouds.at(jobs[0].particles).size();
  systems::DiagramBuilder<double> builder;
  multibody::MultibodyPlantConfig plant_config;
  plant_config.time_step = sim_params.dt;
  plant_config.discrete_contact_approximation = "lagged";
  auto [plant, scene_graph] =
      multibody::AddMultibodyPlant(plant_config, &builder);

  // The table: the box of AddFrankaToPlant, made wide enough for all copies.
  const multibody::CoulombFriction<double> friction(1, 1);
  plant.RegisterCollisionGeometry(
      plant.world_body(),
      RigidTransformd(Vector3d(0.6, 0.6, 0.5 * FLAGS_table_height)),
      geometry::Box(3, 3, FLAGS_table_height), "table", friction);

  // The tools: the sphere and the peg above it (end_effector_full.urdf).
  const auto tiny = multibody::SpatialInertia<double>::SolidSphereWithMass(
      1e-4, FLAGS_tip_radius);
  std::vector<multibody::ModelInstanceIndex> tools;
  std::vector<Vector3d> shift;
  std::vector<Vector3d> dough;
  geometry::GeometrySet tool_geometry;
  for (int i = 0; i < n; i++) {
    const std::string id = std::to_string(i);
    shift.emplace_back(offsets[i].first * cell, offsets[i].second * cell, 0);
    const std::vector<Vector3d>& P = clouds.at(jobs[i].particles);
    DRAKE_THROW_UNLESS(P.size() == n_particles);
    for (const Vector3d& p : P) dough.push_back(p + shift[i]);
    const auto tool = plant.AddModelInstance("tool" + id);
    tools.push_back(tool);
    const auto& bx = plant.AddRigidBody("bx" + id, tool, tiny);
    const auto& by = plant.AddRigidBody("by" + id, tool, tiny);
    const auto& bz = plant.AddRigidBody(
        "tip" + id, tool,
        multibody::SpatialInertia<double>::SolidSphereWithMass(jobs[i].mass,
                                                               FLAGS_tip_radius));
    tool_geometry.Add(plant.RegisterCollisionGeometry(
        bz, RigidTransformd::Identity(), geometry::Sphere(FLAGS_tip_radius), "tip" + id,
        friction));
    tool_geometry.Add(plant.RegisterCollisionGeometry(
        bz, RigidTransformd(Vector3d(0, 0, 0.0466 + FLAGS_tip_radius)),
        geometry::Cylinder(0.0127, 0.1016), "peg" + id, friction));
    const multibody::RigidBody<double>* parents[3] = {&plant.world_body(), &bx,
                                                      &by};
    const multibody::RigidBody<double>* children[3] = {&bx, &by, &bz};
    for (int j = 0; j < 3; j++) {
      const std::string name = "tool" + id + "_" + std::to_string(j);
      const auto& joint = plant.AddJoint<multibody::PrismaticJoint>(
          name, *parents[j], {}, *children[j], {}, Vector3d::Unit(j));
      plant.AddJointActuator(name, joint);
    }
    plant.set_gravity_enabled(tool, false);
  }
  plant.ExcludeCollisionGeometriesWithCollisionFilterGroupPair(
      {"tools", tool_geometry}, {"tools", tool_geometry});

  auto& model = plant.mutable_deformable_model();
  model.RegisterMpmParticle(
      dough, std::vector<Vector3d>(dough.size(), Vector3d::Zero()),
      FLAGS_dough_volume / n_particles);
  model.SetMpmConfig(MakeMpmConfig(mpm_params, sim_params, false));
  plant.Finalize();

  auto diagram = builder.Build();
  systems::Simulator<double> simulator(*diagram);
  auto& context =
      plant.GetMyMutableContextFromRoot(&simulator.get_mutable_context());
  std::vector<std::vector<Vector3d>> path(n);
  for (int i = 0; i < n; i++) {
    plant.SetPositions(&context, tools[i], jobs[i].x[0] + shift[i]);
    plant.SetVelocities(&context, tools[i], jobs[i].v[0]);
    plant.get_actuation_input_port(tools[i])
        .FixValue(&context, VectorXd::Zero(3).eval());
    path[i].push_back(jobs[i].x[0]);
  }
  simulator.Initialize();

  const int steps = std::lround(jobs[0].duration / sim_params.dt);
  std::vector<size_t> knot(n, 0);
  for (int s = 0; s < steps; s++) {
    const double t = s * sim_params.dt;
    for (int i = 0; i < n; i++) {
      const Job& job = jobs[i];
      size_t& k = knot[i];
      while (k + 1 < job.t.size() && t >= job.t[k + 1] - 1e-9) k++;
      Vector3d x_ref = job.x[k] + shift[i];
      if (k + 1 < job.t.size()) {
        x_ref += (t - job.t[k]) / (job.t[k + 1] - job.t[k]) *
                 (job.x[k + 1] - job.x[k]);
      }
      // The reference velocity of a knot is that of the segment ending there.
      const Vector3d v_ref = job.v[std::min(k + 1, job.t.size() - 1)];
      const Vector3d x = plant.GetPositions(context, tools[i]);
      const Vector3d v = plant.GetVelocities(context, tools[i]);
      plant.get_actuation_input_port(tools[i])
          .FixValue(&context, VectorXd(job.kp * (x_ref - x) +
                                       job.kd * (v_ref - v) + job.f[k]));
    }
    simulator.AdvanceTo((s + 1) * sim_params.dt);
    for (int i = 0; i < n; i++) {
      path[i].push_back(Vector3d(plant.GetPositions(context, tools[i])) -
                        shift[i]);
    }
  }
  const auto& data =
      plant.get_output_port(plant.deformable_model().mpm_output_port_index())
          .Eval<multibody::gmpm::MpmPortData<multibody::gmpm::config::GpuT>>(
              context);
  DRAKE_THROW_UNLESS(data.pos.size() == dough.size());
  for (int i = 0; i < n; i++) {
    std::vector<Vector3d> end;
    for (size_t j = 0; j < n_particles; j++) {
      end.push_back(
          data.pos[i * n_particles + j].template cast<double>() -
          shift[i]);
    }
    Write(out, end);
    Write(out, path[i]);
  }
  out->flush();
}

int DoMain() {
  const auto sim_params = yaml::LoadYamlFile<ElastoPlasticSimParams>(
      FindResource(kRelativeParamFolder + "elastoplastic_sim_params.yaml")
          .get_absolute_path_or_throw());
  auto mpm_params = yaml::LoadYamlFile<MpmParams>(
      FindResource(kRelativeParamFolder + "mpm_params.yaml")
          .get_absolute_path_or_throw());
  mpm_params.contact_friction_mu *= FLAGS_friction_scale;
  mpm_params.particle_yield_stress *= FLAGS_yield_scale;
  std::ofstream out(FLAGS_out, std::ios::binary);
  DRAKE_THROW_UNLESS(out.good());
  std::map<std::string, std::vector<Vector3d>> clouds;
  const std::vector<Job> jobs = ReadJobs(FLAGS_jobs);
  const double cell = mpm_params.grid_block_spacing / (1 << mpm_params.domain_bits);
  for (const Job& job : jobs) {
    if (!clouds.count(job.particles)) {
      clouds[job.particles] = ReadParticles(job.particles);
    }
  }
  const auto offsets = Offsets(clouds, cell, 1 << mpm_params.domain_bits);
  const size_t largest = std::min<size_t>(offsets.size(), FLAGS_batch);
  for (size_t i = 0; i < jobs.size();) {
    std::vector<Job> batch;
    while (i < jobs.size() && batch.size() < largest &&
           (batch.empty() || jobs[i].duration == batch[0].duration)) {
      batch.push_back(jobs[i++]);
    }
    Run(batch, clouds, offsets, cell, sim_params, mpm_params, &out);
    std::cout << "ran " << batch.size() << " jobs at once, " << i << " of "
              << jobs.size() << std::endl;
  }
  std::cout << "done: " << jobs.size() << " jobs" << std::endl;
  return 0;
}

}  // namespace deformable
}  // namespace examples
}  // namespace drake

int main(int argc, char* argv[]) {
  gflags::ParseCommandLineFlags(&argc, &argv, true);
  return drake::examples::deformable::DoMain();
}

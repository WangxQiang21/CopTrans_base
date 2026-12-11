#pragma once

#include "fwis_hybrid_joint/model.hpp"

namespace fwis_hybrid_joint {

using AssemblyDistanceMatrix = std::vector<std::vector<double>>;

// Obstacle-aware ordering hint, indexed by vehicle and dock respectively.
// Disconnected pairs have infinite estimates. The certifier owns feasibility.
std::optional<AssemblyDistanceMatrix> coarse_dock_distances(
  const GridSnapshot&, const std::vector<Pose2d>& starts,
  const std::vector<Pose2d>& docks, double half_width,
  Clock::time_point deadline = Clock::time_point::max(), const Cancel& cancel = {});

// Reserve every closed map cell intersecting the parked OBB footprint.
// Shape supplies the full length and width in metres. An empty result means
// the operation could not finish or the inputs were invalid.
std::shared_ptr<const GridSnapshot> parking_reservation_grid(
  const std::shared_ptr<const GridSnapshot>&, const std::vector<Pose2d>&,
  std::array<double, 2> shape, Clock::time_point deadline = Clock::time_point::max(),
  const Cancel& cancel = {});

struct AssemblyGuideResult {
  std::optional<Plan> plan;
  std::vector<Audit> audits;
  std::optional<Plan> coarse_plan;
  std::optional<Plan> dock_alignment_plan;
};

// Clearance-guided straight segments and stationary chassis turns, certified
// continuously against the supplied single-vehicle request. Smooth recovery
// retains the first certified guide for group scheduling.
AssemblyGuideResult guide_assembly_approach(
  const Request&, Clock::time_point deadline, const Cancel& cancel = {},
  std::optional<std::array<double, 2>> shape = std::nullopt, bool refine = true,
  bool align_at_dock = false);

Result solve_assembly_approach(const Request&, Clock::time_point deadline,
                               const Cancel& cancel = {}, const SolveOptions& options = {});

std::optional<Plan> single_vehicle_aisle_guide(const Request&, Clock::time_point deadline, const Cancel&,
                                              std::string& reason, bool passage_quality = false);
double single_passage_cost(const Plan&);
bool prefer_single_passage(const Plan& candidate,const Plan& incumbent);

}  // namespace fwis_hybrid_joint

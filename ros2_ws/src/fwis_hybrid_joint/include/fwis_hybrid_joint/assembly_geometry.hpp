#pragma once

#include "fwis_hybrid_joint/model.hpp"

namespace fwis_hybrid_joint {

using AssemblyDistanceMatrix = std::array<std::array<double, 3>, 3>;

// Obstacle-aware ordering hint, indexed by vehicle and dock respectively.
// Disconnected pairs have infinite estimates. The certifier owns feasibility.
std::optional<AssemblyDistanceMatrix> coarse_dock_distances(
  const GridSnapshot&, const std::array<Pose2d, 3>& starts,
  const std::array<Pose2d, 3>& docks, double half_width,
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
};

// Clearance-guided straight segments and stationary chassis turns, certified
// continuously against the supplied single-vehicle request.
AssemblyGuideResult guide_assembly_approach(
  const Request&, Clock::time_point deadline, const Cancel& cancel = {},
  std::optional<std::array<double, 2>> shape = std::nullopt);

}  // namespace fwis_hybrid_joint

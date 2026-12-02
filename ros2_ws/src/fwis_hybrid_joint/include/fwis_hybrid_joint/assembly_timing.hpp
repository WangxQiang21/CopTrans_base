#pragma once

#include "fwis_hybrid_joint/model.hpp"

namespace fwis_hybrid_joint {

struct AssemblyTrack {
  Plan plan;
  Pose2d start;
  double delay_s{};
  Limits limits;
};

struct AssemblyPairProof {
  bool passed{};
  std::string reason;
  double time_s{};
  double min_separating_gap_m{};
  std::size_t intervals{};
};

// Paths must be independently certified for the supplied single-vehicle
// limits. Check their joint motion, including the holds at either end. Shape
// gives the full length and width of both footprints in metres.
AssemblyPairProof assembly_pair_clearance(
  const AssemblyTrack&, const AssemblyTrack&, std::array<double, 2> shape,
  Clock::time_point deadline, const Cancel& cancel = {});

// Search alternative clocks for the longest translation, keeping geometry,
// wheel preparations and every other phase intact. An empty result keeps the
// original certified clock.
std::optional<Plan> retime_assembly_approach(
  const Request&, const Plan&, Clock::time_point deadline, const Cancel& cancel = {});

}  // namespace fwis_hybrid_joint

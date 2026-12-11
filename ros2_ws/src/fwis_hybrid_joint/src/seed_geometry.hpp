#pragma once

#include "fwis_hybrid_joint/formation_collision.hpp"
#include <unordered_map>

namespace fwis_hybrid_joint {
// One search request owns the map index and the swept proofs for its phase shapes.
// Local fits may change boundary conditions. Geometry never crosses a request.
class SeedGeometry {
public:
  struct TimingProof {
    Audit audit;
    double duration_bound{};
  };

  explicit SeedGeometry(const Request& request);
  fwis_planning_core::CollisionReason placement(Pose2d pose, const Headings& headings) const {
    return map_.check(pose,headings.data(),request_.vehicles.size()).reason;
  }
  Audit sweep(const Phase&, Clock::time_point, const Cancel&);
  Audit check(const Request&, const Plan&, Clock::time_point, const Cancel&,
              std::vector<double>* duration_bounds = nullptr);
  // Check just the dynamic inequalities for an already swept phase.
  TimingProof check_timing(const Request&, const Phase&, Clock::time_point, const Cancel&);
  std::size_t sweeps() const { return sweeps_; }
  std::size_t hits() const { return hits_; }
private:
  Request request_;
  FormationCollision map_;
  std::unordered_map<std::string, Audit> phases_;
  std::unordered_map<std::string, TimingProof> timing_;
  std::size_t sweeps_{}, hits_{};
};
}

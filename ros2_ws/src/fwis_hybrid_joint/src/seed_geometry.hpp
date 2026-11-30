#pragma once

#include "rigid_polygon.hpp"
#include <unordered_map>

namespace fwis_hybrid_joint {
// One search request owns the map index and the swept proofs for its phase shapes.
// Local fits may change boundary conditions. Geometry never crosses a request.
class SeedGeometry {
public:
  explicit SeedGeometry(const Request& request);
  Audit sweep(const Phase&, Clock::time_point, const Cancel&);
  Audit check(const Request&, const Plan&, Clock::time_point, const Cancel&,
              std::vector<double>* duration_bounds = nullptr);
  std::size_t sweeps() const { return sweeps_; }
  std::size_t hits() const { return hits_; }
private:
  Request request_;
  FormationCollision map_;
  std::unordered_map<std::string, Audit> phases_;
  std::size_t sweeps_{}, hits_{};
};
}

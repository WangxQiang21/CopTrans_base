#pragma once

#include "fwis_hybrid_joint/model.hpp"

namespace fwis_hybrid_joint
{
using RouteGate = std::array<double, 4>;  // map-frame xmin, xmax, ymin, ymax

bool valid_route_gate(const RouteGate &);
std::size_t advance_route(const std::vector<RouteGate> &, std::size_t next, const Phase &,
  Clock::time_point, const Cancel & = {});
// Witness ordered visits on the continuous reference XY polynomials.
bool route_satisfied(const std::vector<RouteGate> &, const Plan &, Clock::time_point,
  const Cancel & = {});
}  // namespace fwis_hybrid_joint

#pragma once

#include "search_internal.hpp"

namespace fwis_hybrid_joint::search_detail
{
// A separating-axis gap and its derivatives w.r.t. the car centre and heading.
struct FootprintGap
{
  double value, dx, dy, dyaw;
};
using NearbyGaps = std::function<void (Pose2d, double, std::vector<FootprintGap> &)>;

std::optional<Phase> rolling_junction(
  const Request &, const Route &, int gear, const NearbyGaps &,
  const Run &, bool adaptive_clock);
}

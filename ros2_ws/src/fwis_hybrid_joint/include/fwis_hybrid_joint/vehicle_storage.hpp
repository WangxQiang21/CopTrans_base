#pragma once

#include <cstddef>

namespace fwis_hybrid_joint {
// Upper bound for inline per-vehicle storage. The request determines the
// active cardinality of every planning, certification and playback operation.
inline constexpr std::size_t max_vehicle_count = 8;
}

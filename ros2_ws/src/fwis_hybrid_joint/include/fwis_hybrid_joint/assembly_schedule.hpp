#pragma once

#include "fwis_hybrid_joint/assembly_timing.hpp"

#include <cstdint>
#include <limits>

namespace fwis_hybrid_joint
{
struct AssemblySchedulePath {
  std::uint32_t vehicle_id{};
  AssemblyTrack track;
  double length_m{std::numeric_limits<double>::infinity()};
  double task_duration_cap{300.};
};

struct AssemblyScheduleTiming {
  std::uint32_t vehicle_id{};
  double delay_s{};
  std::optional<std::size_t> retimed_phase;
  double added_motion_time_s{};
};

struct AssemblyScheduleCheck {
  std::uint32_t first{}, second{};
  double delay_s{};
  AssemblyPairProof proof;
};

struct AssemblySchedule {
  std::vector<AssemblyScheduleTiming> timing;
  std::vector<AssemblyScheduleCheck> pair_checks, simultaneous_conflicts;
  std::vector<std::uint32_t> priority;
  double duration_s{}, weighted_wait_s{};
};

struct AssemblyScheduleResult {
  std::optional<AssemblySchedule> schedule;
  std::vector<AssemblyScheduleCheck> rejected;
  std::string reason;
};

// Coordinate independently certified single-vehicle paths without changing
// their geometry or modes. shape is the full padded body length and width.
AssemblyScheduleResult schedule_assembly(const std::vector<AssemblySchedulePath>&,
    std::array<double,2> shape, double time_limit_s, Clock::time_point deadline,
    const Cancel& cancel = {});
} // namespace fwis_hybrid_joint

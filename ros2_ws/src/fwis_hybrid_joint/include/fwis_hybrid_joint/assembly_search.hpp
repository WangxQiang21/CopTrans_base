#pragma once

#include "fwis_hybrid_joint/assembly_schedule.hpp"

#include <map>

namespace fwis_hybrid_joint {

enum class AssemblyStrategy { Full, Lazy, Hungarian, SpatialST };
using AssemblyAssignment = std::vector<std::size_t>;
using AssemblyAssignmentCosts = std::vector<std::vector<std::optional<double>>>;

struct AssemblySearchRequest {
  Request single;
  std::vector<std::uint32_t> ids;
  std::vector<Pose2d> starts, docks;
  std::optional<AssemblyAssignment> fixed; // One-based dock per vehicle.
  std::array<double, 2> pair_shape{};
  double solve_budget_s{8.};
  double chassis_length_m{};
  AssemblyStrategy strategy{AssemblyStrategy::Full};
  bool approach_guide{};
};

struct AssemblySearchPath {
  std::uint32_t vehicle_id{};
  std::size_t slot{};
  Request request;
  Plan plan;
  Pose2d start{}, dock{};
  double length_m{};
  std::string source;
};

struct AssemblySearchEvidence {
  std::uint32_t vehicle_id{};
  std::size_t slot{};
  std::string status, reason, operation, modes;
  double wall_s{}, worker_wall_s{}, native_retime_s{}, budget_s{};
  std::optional<double> length_m;
  bool docking_timeout{}, native_graph_path{}, retimed_motion{}, prefetched{};
  std::optional<Audit> certificate;
  std::vector<std::size_t> reserved_docks;
  std::vector<Audit> guided_candidates;
};

struct AssemblySearchConflict {
  AssemblyAssignment assignment;
  std::vector<AssemblyScheduleCheck> conflicts;
};

struct AssemblySearchResult {
  std::string status, reason, assignment_policy;
  AssemblyStrategy strategy{AssemblyStrategy::Full};
  std::optional<AssemblySchedule> schedule;
  std::vector<AssemblySearchPath> paths;
  std::vector<AssemblySearchEvidence> evidence;
  std::vector<AssemblySearchConflict> conflicts;
  std::map<std::string, double> stages;
  double wall_s{}, resolution{};
  std::size_t dock_pair_queries{}, schedule_calls{}, distinct_assignments_evaluated{};
  std::optional<AssemblyAssignment> static_assignment;
  std::optional<AssemblyAssignmentCosts> static_cost_s;
  std::optional<std::size_t> spatial_conflict_pairs;
  AssemblyAssignment nearest_slots;
  std::vector<double> nearest_lengths;
};

// Search, certify and coordinate the individual approaches to fixed cargo mounts.
// Invoke from the standalone native runner. The caller must be single-threaded
// when launching the process-isolated nonlinear solver workers.
AssemblySearchResult search_assembly(const AssemblySearchRequest&, Clock::time_point deadline,
                                     const Cancel& cancel = {});

}  // namespace fwis_hybrid_joint

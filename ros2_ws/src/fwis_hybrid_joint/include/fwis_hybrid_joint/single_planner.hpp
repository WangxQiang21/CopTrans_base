#pragma once
#include "fwis_hybrid_joint/model.hpp"

namespace fwis_hybrid_joint {
// Statistics are optional. No candidate or map is shared between requests.
struct SingleCandidate {
  std::string source, reason;
  double elapsed{}, seconds{}, length{};
  int switches{}, stops{}, reversals{};
  bool selected{}, pure_a{true};
  int parent_index{-1};
};
struct SingleStats {
  double search_s{}, geometry_s{}, retime_s{}, internal_certify_s{};
  size_t expanded_nodes{}, collision_queries{}, analytic_attempts{}, accepted_shortcuts{};
  size_t feasible_candidates{}, rejected_candidates{};
  double minimum_s{};
  std::optional<Plan> clock_parent_plan;
  std::vector<SingleCandidate> candidates;
};
Result solve_single(const Request&, Clock::time_point, const Cancel& = {},
                    bool ackermann_only = false, SingleStats* = nullptr);
}

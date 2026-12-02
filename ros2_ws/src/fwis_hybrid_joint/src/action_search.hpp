#pragma once

#include "search_internal.hpp"

namespace fwis_hybrid_joint::search_detail {

// Each proposal contains the complete, timed task. Only this selector can
// replace the incumbent, after checking the original request.
class ActionCandidates {
public:
  ActionCandidates(const Request&, const SolveOptions&, Result&, Clock::time_point begin);
  bool submit(Plan, const Run&, const char* source, bool fit_clock = false);

private:
  const Request& request_;
  const SolveOptions& options_;
  Result& result_;
  Clock::time_point begin_;
};

// A guide supplies optional positions to connect. Nodes retain actual chassis
// and wheel boundary conditions. Edges are swept A, O and S phases.
void search_motion_actions(const Request&, const std::vector<Pose2d>& stations,
                           const Run&, ActionCandidates&, Result&, const Plan& prefix = {});

}  // namespace fwis_hybrid_joint::search_detail

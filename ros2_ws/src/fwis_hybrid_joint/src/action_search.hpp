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

}  // namespace fwis_hybrid_joint::search_detail

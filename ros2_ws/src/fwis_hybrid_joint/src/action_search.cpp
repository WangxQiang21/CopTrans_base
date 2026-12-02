#include "action_search.hpp"

#include <algorithm>
#include <string_view>
#include <tuple>

namespace fwis_hybrid_joint::search_detail {
namespace {
bool aligned(const Result& result) {
  return result.terminal_alignment == "aligned" || result.terminal_alignment == "already_aligned";
}

auto mission_cost(const Plan& plan, double switch_time) {
  int switches = 0;
  int stops = 0;
  std::optional<Mode> previous;
  for (const auto& phase : plan.phases) {
    if (phase.kind != Kind::Motion) continue;
    if (previous) {
      ++stops;
      switches += phase.mode != *previous;
    }
    previous = phase.mode;
  }
  // The protocol base preparation time is also the preference against switching.
  const double seconds = duration(plan);
  const double score = seconds + switches * switch_time;
  return std::tuple{std::llround(score * 100.), switches, stops, seconds};
}

bool time_limit(std::string_view reason) {
  return reason.find("SPEED") != reason.npos || reason.find("RATE") != reason.npos ||
         reason.find("ACCELERATION") != reason.npos || reason.find("JERK") != reason.npos;
}

bool fit_time(const Request& r, Plan& plan, const Run& run) {
  for (int retry = 0; retry < 12 && !run.stop(); ++retry) {
    std::vector<double> bounds;
    const auto proof = run.geometry->check(r, plan, run.end, run.cancel, &bounds);
    if (proof.executable) {
      Plan faster = plan;
      for (std::size_t phase = 0; phase < bounds.size(); ++phase) {
        faster.phases[phase].duration = std::min(plan.phases[phase].duration, bounds[phase] * 1.00001);
      }
      if (duration(faster) < duration(plan) && run.check(r, faster).executable) plan = std::move(faster);
      return true;
    }
    if (!time_limit(proof.reason) || proof.phase >= plan.phases.size() ||
        plan.phases[proof.phase].kind != Kind::Motion) return false;
    // Use an explicit derivative scale bound where available. A failed proof
    // has no whole-phase bound, so stretch only the offending phase.
    auto& phase = plan.phases[proof.phase];
    const double extra = r.task_duration_cap - duration(plan);
    if (extra <= 1.e-7) return false;
    phase.duration += std::min(extra * .99, .22 * phase.duration);
  }
  return false;
}

}  // namespace

ActionCandidates::ActionCandidates(const Request& request, const SolveOptions& options,
                                   Result& result, Clock::time_point begin)
    : request_(request), options_(options), result_(result), begin_(begin) {}

bool ActionCandidates::submit(Plan plan, const Run& run, const char* source, bool fit_clock) {
  if (plan.phases.empty() || run.stop()) return false;
  const auto begin = Clock::now();
  const bool timed = !fit_clock || fit_time(request_, plan, run);
  Result candidate;
  if (timed) {
    candidate.plan = std::move(plan);
    align_terminal(request_, run, candidate);
  }
  const bool better = timed && (!result_.plan ||
    (aligned(candidate) != aligned(result_) ? aligned(candidate) :
      mission_cost(*candidate.plan, request_.limits.prepare_time) <
      mission_cost(*result_.plan, request_.limits.prepare_time)));
  const bool permitted = better &&
    (!options_.accept_route || options_.accept_route(*candidate.plan, run.end, run.cancel));
  const bool executable = permitted && certify(request_, *candidate.plan, run.end, run.cancel).executable;
  const double seconds = std::chrono::duration<double>(Clock::now() - begin).count();
  if (!better) return false;
  result_.attempts.push_back({source, executable ? "CERTIFIED" : "REJECTED", 0., 0., seconds, seconds});
  if (!executable) return false;
  const double elapsed = std::chrono::duration<double>(Clock::now() - begin_).count();
  if (!result_.plan) result_.first_certified_s = elapsed;
  result_.plan = std::move(candidate.plan);
  result_.terminal_alignment = std::move(candidate.terminal_alignment);
  result_.first_policy_compliant_s = elapsed;
  result_.status = "CERTIFIED_POLICY_COMPLIANT";
  result_.reason = source;
  result_.trace.push_back(std::string(source) + ":CERTIFIED");
  return true;
}

}  // namespace fwis_hybrid_joint::search_detail

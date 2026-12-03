#include "action_search.hpp"
#include "fwis_hybrid_joint/route.hpp"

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
  for (auto& phase : plan.phases) {
    if (phase.kind == Kind::Motion && !fit_action_clock(r, phase, run)) return false;
  }
  return run.check(r, plan).executable;
}

// Change the final tangent without moving the endpoints. The correction
// z^4(z-1) has zero derivatives through order three at the start of the
// edited section. Its Bernstein control points are obtained by blossoming.
std::optional<Plan> dock_in_motion(const Request& r,const Plan& plan,const Run& run) {
  if(!r.align_terminal_chassis || plan.phases.size()<3 || plan.phases.back().mode!=Mode::S)return {};
  std::size_t last=plan.phases.size()-1;
  while(last>0 && (plan.phases[last].kind!=Kind::Motion || plan.phases[last].mode==Mode::S))--last;
  const auto& motion=plan.phases[last];
  if(motion.mode!=Mode::A || motion.pieces.size()<2)return {};
  for(std::size_t i=0;i<r.vehicles.size();++i){
    if(motion.gear[i]!=motion.gear[0] ||
       (r.goal.constrain_heading[i] && std::abs(delta(r.goal.reference.yaw,r.goal.heading[i]))>pi/180.))return {};
  }
  const auto& end=motion.pieces.back();
  const double dx=end.x[5]-end.x[4],dy=end.y[5]-end.y[4];
  const double tangent=r.goal.reference.yaw+(motion.gear[0]<0?pi:0.);
  if(std::abs(delta(std::atan2(dy,dx),tangent))>pi/3.)return {};
  const std::array correction{5.*(std::hypot(dx,dy)*std::cos(tangent)-dx),
    5.*(std::hypot(dx,dy)*std::sin(tangent)-dy),5.*(end.yaw[4]-end.yaw[5])};
  for(std::size_t width=2;width<=std::min<std::size_t>(5,motion.pieces.size())&&!run.stop();++width){
    auto adjusted=motion;
    for(std::size_t j=0;j<width;++j){
      auto& p=adjusted.pieces[adjusted.pieces.size()-width+j];
      const double a=double(j)/width,b=double(j+1)/width;
      for(std::size_t k=0;k<6;++k){
        // The blossom is affine in each argument. Substitute k right
        // endpoints and 5-k left endpoints for the local coefficient.
        double weight=0.;
        if(k)weight+=k*(1.-b)*std::pow(b,k-1)*std::pow(a,5-k);
        if(k<5)weight+=(5-k)*(1.-a)*std::pow(b,k)*std::pow(a,4-k);
        weight*=-double(width)/5.;
        p.x[k]+=weight*correction[0];p.y[k]+=weight*correction[1];p.yaw[k]+=weight*correction[2];
      }
    }
    if(!fit_action_clock(r,adjusted,run))continue;
    Plan ready;
    const auto prepare=last && plan.phases[last-1].kind==Kind::Prepare;
    ready.phases.assign(plan.phases.begin(),plan.phases.begin()+last-prepare);
    append_motion(r,ready,std::move(adjusted));
    if(duration(ready)<duration(plan) && run.check(r,ready).executable)return ready;
  }
  return {};
}

}  // namespace

bool fit_action_clock(const Request& r, Phase& phase, const Run& run) {
  if (!run.geometry->sweep(phase, run.end, run.cancel).executable) return false;
  // The local proof has no other phases or task cap in its retry loop.
  // Resizing one clock preserves all spatial proofs and prepared wheel angles.
  for (int retry = 0; retry < 7 && !run.stop(); ++retry) {
    const auto proof = run.geometry->check_timing(r, phase, run.end, run.cancel);
    if (proof.audit.executable) {
      const double earlier = proof.duration_bound * 1.00001;
      if (earlier < .995 * phase.duration) {
        auto faster = phase;
        faster.duration = earlier;
        if (run.geometry->check_timing(r, faster, run.end, run.cancel).audit.executable)
          phase.duration = earlier;
      }
      return true;
    }
    if (!time_limit(proof.audit.reason)) return false;
    phase.duration *= 1.18;
  }
  return false;
}

ActionCandidates::ActionCandidates(const Request& request, const SolveOptions& options,
                                   Result& result, Clock::time_point begin)
    : request_(request), options_(options), result_(result), begin_(begin) {}

bool ActionCandidates::allows(Mode mode) const {
  return mode==Mode::A || options_.enable_edits || options_.initial_sequence.empty();
}

bool ActionCandidates::submit(Plan plan, const Run& run, const char* source, bool fit_clock) {
  if (plan.phases.empty() || run.stop()) return false;
  if(std::any_of(plan.phases.begin(),plan.phases.end(),[&](const Phase& phase){return !allows(phase.mode);}))
    return false;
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
    route_satisfied(request_.ordered_reference_gates,*candidate.plan,run.end,run.cancel) &&
    (!options_.accept_route || options_.accept_route(*candidate.plan, run.end, run.cancel));
  const bool executable = permitted && run.check(request_, *candidate.plan).executable;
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

void polish_action_clock(const Request& r, Phase& phase, const Run& run) {
  if (phase.kind != Kind::Motion || phase.mode == Mode::S ||
      phase.pieces.size() < 2 || run.stop()) return;
  const std::array ramps{phase.cruise_ramp_fraction, cruise_ramps[0],
    cruise_ramps[1], cruise_ramps[2], cruise_ramps[3], 0.};
  for (auto it = ramps.begin(); it != ramps.end() && !run.stop(); ++it) {
    if (std::find(ramps.begin(), it, *it) != it) continue;
    auto trial = phase;
    trial.cruise_ramp_fraction = *it;
    trial.duration *= .997;
    if (trial.duration < r.limits.min_motion_duration) continue;
    auto executable = [&] {
      return run.geometry->check_timing(r, trial, run.end, run.cancel).audit.executable;
    };
    if (!executable()) continue;
    // At fixed geometry and ramp width each dynamic bound scales
    // monotonically with duration. Keep the proved end of the bracket.
    double slower = trial.duration;
    double faster = r.limits.min_motion_duration;
    for (int step = 0; step < 9 && slower - faster > .10 && !run.stop(); ++step) {
      trial.duration = .5 * (faster + slower);
      if (executable()) slower = trial.duration;
      else faster = trial.duration;
    }
    phase.cruise_ramp_fraction = *it;
    phase.duration = slower;
  }
}

void ActionCandidates::polish_clock(const Run& run) {
  if (!result_.plan || !run.geometry || run.stop()) return;
  auto plan = *result_.plan;
  if (auto docked = dock_in_motion(request_, plan, run)) plan = std::move(*docked);
  for (auto& phase : plan.phases) polish_action_clock(request_, phase, run);
  if (duration(plan) >= duration(*result_.plan) - .001 || run.stop()) return;
  const auto source = result_.reason;
  if (submit(std::move(plan), run, source.c_str()))
    result_.trace.push_back("ACTION_CLOCK_POLISHED");
}

}  // namespace fwis_hybrid_joint::search_detail

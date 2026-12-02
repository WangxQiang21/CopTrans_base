#include "fwis_hybrid_joint/assembly_schedule.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace fwis_hybrid_joint
{
namespace
{
constexpr auto max_vehicles = Headings{}.size();
constexpr auto infinity = std::numeric_limits<double>::infinity();
constexpr double time_tolerance = 1e-9;
using Indices = std::array<std::size_t, max_vehicles>;
using Delays = std::array<double, max_vehicles>;
using Rank = std::tuple<double, double, double>;
using Pair = std::pair<std::size_t, std::size_t>;

struct Option {
  double delay{}, duration{}, extension{};
  std::optional<std::size_t> phase;
  std::optional<AssemblyTrack> prepared;
};
struct Group {
  Indices options{};
  Rank rank;
};
struct Release {
  Delays waits{};
  double horizon{};
};

double round_time(double value)
{
  return std::nearbyint(value * 1e9) / 1e9;
}

class ScheduleSearch
{
public:
  ScheduleSearch(const std::vector<AssemblySchedulePath>& paths, std::array<double,2> shape,
      Clock::time_point deadline, const Cancel& cancel)
  : shape_(shape), deadline_(deadline), cancel_(cancel)
  {
    if (paths.empty() || paths.size() > max_vehicles ||
        !std::all_of(shape.begin(), shape.end(), [](double x) {return std::isfinite(x) && x > 0.;})) {
      throw std::invalid_argument("invalid assembly schedule fleet or padded body shape");
    }
    for (const auto& path : paths) paths_.push_back(&path);
    std::sort(paths_.begin(), paths_.end(), [](const auto* a, const auto* b) {
      return a->vehicle_id < b->vehicle_id;
    });
    for (std::size_t i = 0; i < paths_.size(); ++i) {
      const auto& path = *paths_[i];
      const auto& start = path.track.start;
      if (!path.vehicle_id || (i && path.vehicle_id == paths_[i-1]->vehicle_id) ||
          !(path.length_m >= 0.) || !std::isfinite(path.task_duration_cap) || path.task_duration_cap <= 0. ||
          !std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.yaw) ||
          !std::all_of(path.track.plan.phases.begin(), path.track.plan.phases.end(), [](const auto& p) {
            return std::isfinite(p.duration) && p.duration > 0.;
          })) {
        throw std::invalid_argument("invalid assembly schedule path");
      }
      durations_[i] = duration(path.track.plan);
      if (!std::isfinite(durations_[i])) throw std::invalid_argument("invalid assembly path duration");
      release_tracks_.push_back(path.track);
      for (std::size_t first = 0; first < i; ++first) pairs_.emplace_back(first, i);
      priority_.push_back(i);
    }
    std::sort(pairs_.begin(), pairs_.end());
    std::stable_sort(priority_.begin(), priority_.end(), [this](auto a, auto b) {
      return paths_[a]->length_m < paths_[b]->length_m;
    });
    for (std::size_t rank = 0; rank < priority_.size(); ++rank) {
      weights_[priority_[rank]] = std::ldexp(1., -static_cast<int>(rank));
    }
  }

  AssemblyScheduleResult run(double time_limit)
  {
    if (std::isnan(time_limit) || time_limit < 0.) throw std::invalid_argument("invalid assembly schedule horizon");
    for (std::size_t i = 0; i < paths_.size(); ++i) {
      if (durations_[i] > time_limit + time_tolerance || durations_[i] > paths_[i]->task_duration_cap) {
        result_.reason = "assembly_time_limit";
        return std::move(result_);
      }
    }
    if (interrupted()) return std::move(result_);

    std::vector<AssemblyScheduleCheck> direct;
    for (const auto& [i, j] : pairs_) {
      auto proof = release_check(i, j, 0.);
      if (interrupted()) return std::move(result_);
      if (!proof.passed) conflicts_.push_back(check_row(i, j, 0., proof));
      direct.push_back(check_row(i, j, 0., std::move(proof)));
    }
    if (conflicts_.empty()) {
      result_.schedule = make_schedule({}, {}, {}, std::move(direct));
      return std::move(result_);
    }

    const auto fallback = best_releases(time_limit);
    if (!interrupted()) {
      if (fallback) time_limit = std::min(time_limit, fallback->horizon);
      else {
        double cap = 0.;
        for (const auto* path : paths_) cap = std::max(cap, path->task_duration_cap);
        time_limit = std::min(time_limit, cap);
      }
      search_speed_options(time_limit, fallback ? fallback->waits : Delays{});
    }
    if (!result_.schedule && fallback && result_.reason != "assembly_schedule_cancelled") {
      std::vector<AssemblyScheduleCheck> checks;
      for (const auto& [i, j] : pairs_) {
        const double delta = fallback->waits[j] - fallback->waits[i];
        checks.push_back(check_row(i, j, 0., release_check(i, j, delta)));
      }
      result_.schedule = make_schedule(fallback->waits, {}, {}, std::move(checks));
    } else if (!result_.schedule && result_.reason.empty()) {
      result_.reason = "no_assembly_schedule";
    }
    if (!result_.schedule && result_.rejected.empty()) result_.rejected = conflicts_;
    return std::move(result_);
  }

private:
  bool interrupted()
  {
    if (cancel_ && cancel_()) result_.reason = "assembly_schedule_cancelled";
    else if (Clock::now() >= deadline_) result_.reason = "assembly_schedule_budget";
    return !result_.reason.empty();
  }

  AssemblyScheduleCheck check_row(std::size_t i, std::size_t j, double delay, AssemblyPairProof proof) const
  {
    return {paths_[i]->vehicle_id, paths_[j]->vehicle_id, delay, std::move(proof)};
  }

  const AssemblyPairProof& release_check(std::size_t i, std::size_t j, double delta)
  {
    if (i > j) {
      std::swap(i, j);
      delta = -delta;
    }
    const auto [entry, inserted] = release_cache_.try_emplace({i, j, delta});
    if (inserted) {
      release_tracks_[i].delay_s = std::max(0., -delta);
      release_tracks_[j].delay_s = std::max(0., delta);
      entry->second = assembly_pair_clearance(release_tracks_[i], release_tracks_[j], shape_, deadline_, cancel_);
    }
    return entry->second;
  }

  bool compatible_release(const Indices& order, std::size_t placed, const Delays& waits, double delay)
  {
    const auto current = order[placed];
    for (std::size_t k = 0; k < placed; ++k) {
      const auto earlier = order[k];
      const auto& proof = release_check(earlier, current, delay - waits[earlier]);
      if (!proof.passed) {
        if (result_.rejected.size() < 8) result_.rejected.push_back(check_row(earlier, current, delay, proof));
        return false;
      }
    }
    return true;
  }

  std::optional<double> first_release(const Indices& order, std::size_t placed, const Delays& waits,
      double time_limit)
  {
    Delays endings{};
    double latest = 0.;
    for (std::size_t k = 0; k < placed; ++k) {
      const auto earlier = order[k];
      endings[k] = waits[earlier] + durations_[earlier];
      latest = std::max(latest, endings[k]);
    }
    std::sort(endings.begin(), endings.begin() + placed);
    const auto i = order[placed];
    double whole = 0.;
    std::size_t end = 0;
    // Merge whole-second waits and the exact completion times of earlier paths.
    while (whole <= latest || end < placed) {
      const double boundary = end < placed ? endings[end] : infinity;
      const double delay = std::min(whole <= latest ? whole : infinity, boundary);
      if (delay + durations_[i] > time_limit + time_tolerance ||
          delay + durations_[i] > paths_[i]->task_duration_cap || interrupted()) return {};
      if (compatible_release(order, placed, waits, delay)) return delay;
      if (whole == delay) {
        const auto next = whole + 1.;
        whole = next > whole ? next : infinity;
      }
      while (end < placed && endings[end] == delay) ++end;
    }
    return {};
  }

  std::optional<Release> best_releases(double time_limit)
  {
    std::optional<Release> best;
    std::optional<Rank> best_rank;
    Indices order;
    std::iota(order.begin(), order.end(), 0);
    const auto end = order.begin() + paths_.size();
    do {
      Delays waits{};
      double horizon = 0., weighted = 0., sum = 0.;
      std::size_t placed = 0;
      for (; placed < paths_.size(); ++placed) {
        const auto i = order[placed];
        const auto delay = first_release(order, placed, waits, time_limit);
        if (!delay) break;
        waits[i] = *delay;
        horizon = std::max(horizon, durations_[i] + *delay);
        weighted += weights_[i] * *delay;
        sum += *delay;
      }
      if (interrupted()) return best;
      if (placed != paths_.size()) continue;
      const Rank rank{round_time(horizon + weighted), round_time(horizon), sum};
      if (best_rank && rank >= *best_rank) continue;
      best = Release{waits, horizon};
      best_rank = rank;
      time_limit = std::min(time_limit, std::get<0>(rank));
      if (sum == 0.) break;
    } while (std::next_permutation(order.begin(), end));
    return best;
  }

  std::vector<Option> timing_options(std::size_t i, double time_limit, double release) const
  {
    const auto& path = *paths_[i];
    const auto& phases = path.track.plan.phases;
    const double base = durations_[i];
    const double spare = std::min(time_limit, path.task_duration_cap) - base;
    std::vector<Option> options{{0., base, 0., {}, {}}};
    if (release > 0.) options.push_back({release, base, 0., {}, {}});
    if (spare <= 0.) return options;

    std::size_t first = phases.size(), longest = phases.size();
    for (std::size_t j = 0; j < phases.size(); ++j) {
      const auto& phase = phases[j];
      if (phase.kind != Kind::Motion || phase.mode == Mode::S) continue;
      if (first == phases.size()) first = longest = j;
      if (phase.duration > phases[longest].duration) longest = j;
    }
    if (first == phases.size()) return options;
    std::vector<std::pair<double,double>> additions;
    const auto steps = static_cast<unsigned>(std::min(12., std::ceil(spare / .5)));
    for (unsigned step = 1; step <= steps; ++step) {
      const double fraction = static_cast<double>(step) / steps;
      additions.emplace_back(0., spare * (fraction * fraction));
    }
    if (release > 0.) for (double fraction : {.25, .5, .75, 1.}) {
      const std::pair add{release * (1. - fraction), release * fraction};
      if (std::find(additions.begin(), additions.end(), add) == additions.end()) additions.push_back(add);
    }
    for (const auto& [delay, extension] : additions) options.push_back({delay, base + extension, extension, first, {}});
    if (longest != first) for (const auto& [delay, extension] : additions) {
      options.push_back({delay, base + extension, extension, longest, {}});
    }
    return options;
  }

  void collect_groups(std::size_t i, Group partial, double time_limit, std::vector<Group>& groups) const
  {
    if (i == paths_.size()) {
      groups.push_back(std::move(partial));
      return;
    }
    const auto [previous_horizon, previous_wait, previous_total] = partial.rank;
    for (std::size_t option = 0; option < options_[i].size(); ++option) {
      const auto& timing = options_[i][option];
      const double end = timing.duration + timing.delay;
      if (end > time_limit + time_tolerance || end > paths_[i]->task_duration_cap) continue;
      partial.options[i] = option;
      partial.rank = {std::max(previous_horizon, end), previous_wait + weights_[i] * timing.delay,
                      previous_total + end};
      collect_groups(i + 1, partial, time_limit, groups);
    }
  }

  const AssemblyTrack& materialize(std::size_t i, std::size_t option)
  {
    auto& timing = options_[i][option];
    if (!timing.prepared) {
      timing.prepared = paths_[i]->track;
      auto& track = *timing.prepared;
      track.delay_s = timing.delay;
      if (timing.phase) track.plan.phases[*timing.phase].duration += timing.extension;
    }
    return *timing.prepared;
  }

  void search_speed_options(double time_limit, const Delays& releases)
  {
    for (std::size_t i = 0; i < paths_.size(); ++i) options_[i] = timing_options(i, time_limit, releases[i]);
    std::vector<Group> ranked;
    collect_groups(0, {}, time_limit, ranked);
    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {return a.rank < b.rank;});
    std::map<std::tuple<std::size_t,std::size_t,std::size_t,std::size_t>, AssemblyPairProof> proofs;
    for (const auto& group : ranked) {
      if (interrupted()) return;
      std::vector<AssemblyScheduleCheck> checks;
      for (const auto& [i, j] : pairs_) {
        const auto a = group.options[i], b = group.options[j];
        const auto [entry, inserted] = proofs.try_emplace({i, j, a, b});
        if (inserted) {
          entry->second = assembly_pair_clearance(materialize(i, a), materialize(j, b), shape_, deadline_, cancel_);
        }
        if (!entry->second.passed) break;
        checks.push_back(check_row(i, j, 0., entry->second));
      }
      if (checks.size() != pairs_.size()) continue;
      Delays delays{}, extensions{};
      std::array<std::optional<std::size_t>, max_vehicles> phases{};
      for (std::size_t i = 0; i < paths_.size(); ++i) {
        const auto& timing = options_[i][group.options[i]];
        delays[i] = timing.delay;
        extensions[i] = timing.extension;
        phases[i] = timing.phase;
      }
      if (!interrupted()) result_.schedule = make_schedule(delays, extensions, phases, std::move(checks));
      return;
    }
  }

  AssemblySchedule make_schedule(const Delays& delays, const Delays& extensions,
      const std::array<std::optional<std::size_t>, max_vehicles>& phases,
      std::vector<AssemblyScheduleCheck> checks) const
  {
    AssemblySchedule schedule;
    for (std::size_t i = 0; i < paths_.size(); ++i) {
      schedule.timing.push_back({paths_[i]->vehicle_id, delays[i], phases[i], extensions[i]});
      schedule.duration_s = std::max(schedule.duration_s, durations_[i] + extensions[i] + delays[i]);
      schedule.weighted_wait_s += weights_[i] * delays[i];
    }
    for (auto i : priority_) schedule.priority.push_back(paths_[i]->vehicle_id);
    schedule.pair_checks = std::move(checks);
    schedule.simultaneous_conflicts = conflicts_;
    return schedule;
  }

  std::array<double,2> shape_;
  Clock::time_point deadline_;
  const Cancel& cancel_;
  std::vector<const AssemblySchedulePath*> paths_;
  Delays durations_{}, weights_{};
  std::vector<std::size_t> priority_;
  std::vector<Pair> pairs_;
  std::vector<AssemblyTrack> release_tracks_;
  std::map<std::tuple<std::size_t,std::size_t,double>, AssemblyPairProof> release_cache_;
  std::array<std::vector<Option>, max_vehicles> options_;
  std::vector<AssemblyScheduleCheck> conflicts_;
  AssemblyScheduleResult result_;
};
} // namespace

AssemblyScheduleResult schedule_assembly(const std::vector<AssemblySchedulePath>& paths,
    std::array<double,2> shape, double time_limit_s, Clock::time_point deadline, const Cancel& cancel)
{
  return ScheduleSearch(paths, shape, deadline, cancel).run(time_limit_s);
}
} // namespace fwis_hybrid_joint

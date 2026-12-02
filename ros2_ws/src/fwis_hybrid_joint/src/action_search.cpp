#include "action_search.hpp"
#include "channel_spline.hpp"

#include <algorithm>
#include <deque>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string_view>
#include <tuple>

namespace fwis_hybrid_joint::search_detail {
namespace {
bool aligned(const Result& result) {
  return result.terminal_alignment == "aligned" || result.terminal_alignment == "already_aligned";
}

auto mission_cost(const Plan& plan) {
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
  // Resolution of the task-time comparison, independent of submission order.
  return std::tuple{std::llround(duration(plan) * 100.), switches, stops, duration(plan)};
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

Point xy(const Pose2d& pose) { return {pose.x, pose.y}; }
double direction(Point a, Point b) { return std::atan2(b.y - a.y, b.x - a.x); }

Headings headings(const Sample& sample, std::size_t count) {
  Headings result{};
  for (std::size_t i = 0; i < count; ++i) result[i] = sample.bodies[i].pose.yaw;
  return result;
}

bool needs_spin(const Headings& a, const Headings& b, std::size_t count, double tolerance = 1.e-8) {
  for (std::size_t i = 0; i < count; ++i)
    if (std::abs(delta(a[i], b[i])) > tolerance) return true;
  return false;
}

// Same-gear, C4 multi-span movement uses one clock between actual stops.
// Two spatial end handles impose the chosen tangent and zero end curvature.
Phase smooth_move(const Route& route, double length, double yaw0, double yaw1,
                  double entry, double exit, double spacing, int max_spans = 28) {
  const int spans = std::clamp(static_cast<int>(std::ceil(length / spacing)), 2, max_spans);
  std::vector<double> knots(6, 0.);
  for (int j = 1; j < spans; ++j) knots.push_back(j);
  knots.insert(knots.end(), 6, spans);
  const int count = spans + 5;
  std::vector<double> x(count), y(count), yaw(count);
  for (int i = 0; i < count; ++i) {
    double station = 0.;
    for (int j = 1; j <= 5; ++j) station += knots[i + j] / (5. * spans);
    const Point q = interpolate(route, station);
    const double turn = station * station * (3. - 2. * station);
    x[i] = q.x;
    y[i] = q.y;
    yaw[i] = std::abs(yaw1 - yaw0) < 1.e-10 ? yaw0 : yaw0 + (yaw1 - yaw0) * turn;
  }
  const auto handle = [&](int i, int step, double tangent) {
    for (int j = 1; j <= 2; ++j) {
      const auto k = i + j * step;
      const double d = std::hypot(x[k] - x[i], y[k] - y[i]);
      x[k] = x[i] + step * d * std::cos(tangent);
      y[k] = y[i] + step * d * std::sin(tangent);
    }
  };
  handle(0, 1, entry);
  handle(count - 1, -1, exit);
  yaw[0] = yaw[1] = yaw[2] = yaw0;
  yaw[count - 1] = yaw[count - 2] = yaw[count - 3] = yaw1;
  const auto xs = hybrid_channel::bezier_spans(std::move(x), spans);
  const auto ys = hybrid_channel::bezier_spans(std::move(y), spans);
  const auto angles = hybrid_channel::bezier_spans(std::move(yaw), spans);
  Phase phase;
  for (int i = 0; i < spans; ++i) phase.pieces.push_back({xs[i], ys[i], angles[i]});
  return phase;
}

void estimate_time(const Request& r, Phase& phase, double length) {
  const auto& limits = r.limits;
  double speed = std::min(limits.speed, limits.wheel_speed);
  if (limits.cargo_center_speed > 0.) speed = std::min(speed, limits.cargo_center_speed);
  time_linear_phase(phase, length, speed, limits.acceleration, limits.jerk, limits.min_motion_duration);
  double factor = 1.;
  // Cheap initial clock estimate. These samples only set an estimate; the
  // continuous clock and swept proofs in the candidate selector are authoritative.
  const int samples = std::max(8, 2 * static_cast<int>(phase.pieces.size()));
  for (int i = 1; i < samples; ++i) {
    const auto at = evaluate_phase(r, phase, phase.duration * i / samples);
    for (std::size_t v = 0; v < r.vehicles.size(); ++v) {
      const auto& body = at.bodies[v];
      double body_cap = limits.speed;
      if (limits.high_steer_speed > 0. &&
          (phase.mode == Mode::O ? std::abs(body.oblique_angle) :
           std::abs(std::atan(limits.wheelbase * .5 * body.curvature))) > limits.high_steer_angle)
        body_cap = std::min(body_cap, limits.high_steer_speed);
      factor = std::max({factor, std::hypot(body.vx, body.vy) / body_cap,
                         std::abs(body.wz) / limits.yaw_rate});
    }
  }
  phase.duration *= factor;
}

struct Node {
  std::size_t station{};
  std::size_t parent{};
  Sample end;
  Plan edge;  // Preparations and any explicit S action are included.
  Gears gear{1, 1, 1};
  double elapsed{};
};

bool equivalent(const Node& a, const Node& b, std::size_t count) {
  if (a.end.mode != b.end.mode || a.gear != b.gear) return false;
  for (std::size_t i = 0; i < count; ++i) {
    const auto& left = a.end.bodies[i];
    const auto& right = b.end.bodies[i];
    if (std::abs(delta(left.pose.yaw, right.pose.yaw)) > 1.e-9 ||
        std::abs(left.curvature - right.curvature) > 1.e-9 ||
        std::abs(left.oblique_angle - right.oblique_angle) > 1.e-9) return false;
  }
  return true;
}

class ActionSearch {
public:
  ActionSearch(const Request& r, const std::vector<Pose2d>& stations, const Run& run,
               ActionCandidates& candidates, const Plan& prefix)
      : r_(r), stations_(stations), run_(run), candidates_(candidates), prefix_(prefix),
        labels_(stations.size()), expansions_(stations.size()), remaining_(stations.size()) {}

  void search();
  std::size_t expanded{}, checked{}, feasible{}, complete{};

private:
  const Request& r_;
  const std::vector<Pose2d>& stations_;
  const Run& run_;
  ActionCandidates& candidates_;
  const Plan& prefix_;
  std::vector<std::vector<std::size_t>> labels_;
  std::vector<unsigned> expansions_;
  std::vector<double> remaining_;
  std::deque<Node> nodes_;
  using Queued = std::pair<double, std::size_t>;
  std::priority_queue<Queued, std::vector<Queued>, std::greater<Queued>> queue_;

  void connect(std::size_t parent, std::size_t station);
  void add(std::size_t parent, std::size_t station, Phase);
  void submit(std::size_t index);
};

void ActionSearch::add(std::size_t parent, std::size_t station, Phase phase) {
  if (run_.stop()) return;
  const auto& from = nodes_[parent];
  const auto count = r_.vehicles.size();
  const auto before = headings(from.end, count);
  const auto* last = parent ? &from.edge.phases.back() : prefix_.phases.empty() ? nullptr : &prefix_.phases.back();
  if (phase.mode == Mode::A) {
    const auto natural = evaluate_geometry(r_, phase, 0.);
    for (std::size_t i = 0; i < count; ++i)
      if (r_.allow_reverse && std::abs(delta(before[i], natural.bodies[i].pose.yaw)) > pi / 2.)
        phase.gear[i] = -1;
  } else if (phase.mode == Mode::O) {
    phase.heading0 = phase.heading1 = before;
    const auto natural = evaluate_geometry(r_, phase, .0);
    for (std::size_t i = 0; i < count; ++i)
      if (r_.allow_reverse && std::abs(natural.bodies[i].oblique_angle) > pi / 2.) phase.gear[i] = -1;
  }
  const auto target = headings(evaluate_geometry(r_, phase, 0.), count);
  auto end = evaluate_geometry(r_, phase, 1.);
  Node node{station, parent, end, {}, phase.gear, 0.};
  if (last) node.edge.phases.push_back(*last);
  std::optional<Phase> spin;
  const double tolerance = !last && phase.mode == Mode::A ? pi / 180. : 1.e-8;
  if (needs_spin(before, target, count, tolerance)) {
    spin = stationary_spin(r_, from.end, target);
    append_motion(r_, node.edge, *spin);
  }
  append_motion(r_, node.edge, std::move(phase));
  if (last) node.edge.phases.erase(node.edge.phases.begin());
  node.elapsed = from.elapsed + duration(node.edge);
  auto& labels = labels_[station];
  const auto old = std::find_if(labels.begin(), labels.end(),
    [&](std::size_t id) { return equivalent(nodes_[id], node, count); });
  if (old != labels.end() && nodes_[*old].elapsed <= node.elapsed) return;
  ++checked;
  if ((spin && !run_.geometry->sweep(*spin, run_.end, run_.cancel).executable) ||
      !run_.geometry->sweep(node.edge.phases.back(), run_.end, run_.cancel).executable) return;
  ++feasible;
  const std::size_t index = nodes_.size();
  if (old == labels.end()) labels.push_back(index);
  else *old = index;
  nodes_.push_back(std::move(node));
  const auto& limits = r_.limits;
  const double speed = limits.cargo_center_speed > 0. ? std::min(limits.speed, limits.cargo_center_speed) : limits.speed;
  queue_.emplace(nodes_.back().elapsed + 1.18 * remaining_[station] / speed, index);
}

void ActionSearch::connect(std::size_t parent, std::size_t station) {
  const auto& from = nodes_[parent];
  const auto a = from.end.reference;
  const auto b = stations_[station];
  const bool formation = r_.vehicles.size() > 1;
  const double yaw_change = formation ? b.yaw - a.yaw : 0.;
  const double chord = distance(xy(a), xy(b));
  if (chord < 1.e-7) {
    if (std::abs(yaw_change) < 1.e-8) return;
    auto rotation = stationary_piece(a);
    for (int i = 1; i <= 5; ++i) rotation.yaw[i] = a.yaw + yaw_change * i / 5.;
    Phase turn;
    turn.pieces.push_back(rotation);
    double arm = 0.;
    for (const auto& f : r_.vehicles) arm = std::max(arm, std::hypot(f[0], f[1]));
    estimate_time(r_, turn, arm * std::abs(yaw_change));
    add(parent, station, std::move(turn));
    return;
  }
  Route route{xy(a)};
  double length = 0.;
  for (std::size_t i = from.station + 1; i <= station; ++i) {
    const Point p = xy(stations_[i]);
    const double step = distance(route.back(), p);
    if (step < 1.e-7) continue;
    length += step;
    route.push_back(p);
  }
  if (route.size() < 2) return;
  const double travel = direction(route.front(), route[1]);
  const double depart = from.end.bodies[0].pose.yaw;
  const double entry = std::cos(delta(travel, depart)) < 0. ? depart + pi : depart;
  const double arrival = direction(route[route.size() - 2], route.back());
  double dock = arrival;
  if (station + 1 == stations_.size() && (r_.align_terminal_chassis || r_.goal.constrain_heading[0])) {
    dock = r_.goal.constrain_heading[0] ? r_.goal.heading[0] : r_.goal.reference.yaw;
    if (std::cos(delta(arrival, dock)) < 0.) dock += pi;
  }
  if (std::abs(yaw_change) < 1.e-8) {
    auto straight = straight_motion(r_, a, b, 1);
    estimate_time(r_, straight, chord);
    add(parent, station, straight);
    straight.mode = Mode::O;
    add(parent, station, std::move(straight));
  }
  if (chord < .35 * r_.limits.radius || run_.stop()) return;
  // Try to carry the chassis and its gear through the long, continuous A edge.
  // An alternate endpoint tangent explicitly explores a stopped transition.
  for (const auto& tangents : {std::pair{entry, dock}, std::pair{travel, arrival}}) {
    auto motion = smooth_move(route, length, a.yaw, a.yaw + yaw_change,
                              tangents.first, tangents.second, std::max(.75,r_.limits.radius));
    estimate_time(r_, motion, length);
    add(parent, station, std::move(motion));
    if (run_.stop()) break;
  }
  if (station + 1 != stations_.size() || std::abs(yaw_change) > 1.e-8 ||
      std::max(std::abs(delta(entry, travel)),std::abs(delta(dock, arrival))) < .15) return;
  // An exact tangent shot can start a turn earlier than the spatial guide.
  // At fixed cargo yaw every mount follows the same translated XY curve.
  for (double scale : {1.35, 1.60}) {
    if (run_.stop()) break;
    for (const auto& shot : tangent_routes({a.x,a.y,entry},{b.x,b.y,dock},
           scale*r_.limits.radius,chord+2.5*r_.limits.radius)) {
      double arc = 0.;
      for(std::size_t i=1;i<shot.size();++i)arc += distance(shot[i-1],shot[i]);
      auto motion = smooth_move(shot,arc,a.yaw,a.yaw,entry,dock,
                                std::max(.35,.5*r_.limits.radius),96);
      estimate_time(r_,motion,arc);
      add(parent,station,std::move(motion));
      if (run_.stop()) break;
    }
  }
}

void ActionSearch::submit(std::size_t index) {
  std::vector<std::size_t> path;
  for (auto at = index; at; at = nodes_[at].parent) path.push_back(at);
  Plan plan = prefix_;
  for (auto it = path.rbegin(); it != path.rend(); ++it) {
    const auto& phases = nodes_[*it].edge.phases;
    plan.phases.insert(plan.phases.end(), phases.begin(), phases.end());
  }
  const auto& end = nodes_[index].end;
  auto target = headings(end, r_.vehicles.size());
  for (std::size_t i = 0; i < r_.vehicles.size(); ++i)
    if (r_.goal.constrain_heading[i]) target[i] = r_.goal.heading[i];
  if (r_.vehicles.size() == 1 && r_.goal.constrain_reference_yaw) target[0] = r_.goal.reference.yaw;
  if (needs_spin(headings(end, r_.vehicles.size()), target, r_.vehicles.size(), pi / 180.))
    append_motion(r_, plan, stationary_spin(r_, end, target));
  ++complete;
  candidates_.submit(std::move(plan), run_, prefix_.phases.empty() ? "ACTION_SEARCH" : "ACTION_SHORTCUT", true);
}

void ActionSearch::search() {
  Sample start;
  start.reference = r_.start.reference;
  for (std::size_t i = 0; i < r_.vehicles.size(); ++i) start.bodies[i].pose.yaw = r_.start.heading[i];
  if (!prefix_.phases.empty()) start = evaluate(r_, prefix_, duration(prefix_));
  for (std::size_t i = remaining_.size() - 1; i > 0; --i)
    remaining_[i - 1] = remaining_[i] + distance(xy(stations_[i - 1]), xy(stations_[i]));
  nodes_.push_back({0, 0, start, {}, {1, 1, 1}, duration(prefix_)});
  labels_[0].push_back(0);
  queue_.emplace(0., 0);
  while (!queue_.empty() && !run_.stop()) {
    const auto index = queue_.top().second;
    queue_.pop();
    const auto station = nodes_[index].station;
    const auto& labels = labels_[station];
    if (std::find(labels.begin(), labels.end(), index) == labels.end()) continue;
    if (station + 1 == stations_.size()) {
      submit(index);
      continue;
    }
    // Keep several different boundary conditions at the same spatial station.
    // This bounded set is a search approximation; certification is unchanged.
    if (expansions_[station]++ >= 6) continue;
    ++expanded;
    const std::size_t last = stations_.size() - 1;
    std::array targets{station + 1, std::min(last, station + 2),
                       std::min(last, station + 4), std::min(last, station + 8), last};
    const auto end = std::unique(targets.begin(), targets.end());
    for (auto next = targets.begin(); next != end && !run_.stop(); ++next) {
      try {
        connect(index, *next);
      } catch (const std::domain_error&) {
        // Singular mount tangent in this analytic proposal.
      }
    }
  }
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
      mission_cost(*candidate.plan) < mission_cost(*result_.plan)));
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

void search_motion_actions(const Request& r, const std::vector<Pose2d>& stations, const Run& run,
                           ActionCandidates& candidates, Result& result, const Plan& prefix) {
  if (stations.size() < 2 || run.stop() || !run.geometry) return;
  const auto begin = Clock::now();
  ActionSearch graph(r, stations, run, candidates, prefix);
  graph.search();
  const double elapsed = std::chrono::duration<double>(Clock::now() - begin).count();
  result.seed_seconds += elapsed;
  result.trace.push_back("ACTION_GRAPH:EXPANDED=" + std::to_string(graph.expanded) +
    ":CHECKED=" + std::to_string(graph.checked) + ":SWEPT=" + std::to_string(graph.feasible) +
    ":COMPLETE=" + std::to_string(graph.complete));
}

}  // namespace fwis_hybrid_joint::search_detail

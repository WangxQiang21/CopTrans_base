#include "single_junction.hpp"
#include "fwis_hybrid_joint/assembly_geometry.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <array>
#include <functional>
#include <iterator>
#include <queue>
#include <unordered_map>

namespace fwis_hybrid_joint::search_detail
{
namespace
{

// Spatial index for single-car swept-footprint queries.
struct Box { double x, y, hx, hy; };

// Coalesce identical horizontal runs across adjacent rows. Each box is the exact
// union of closed occupied cells. This index only filters search edges; the final
// spline is independently certified on the original occupancy grid.
class BodySweep
{
public:
  BodySweep(const Request & r, const Run & run)
  : grid(*r.grid), origin(grid.origin()), hl(r.vehicles[0][2] / 2.), hw(r.vehicles[0][3] / 2.),
    reach(std::hypot(hl, hw)), tile(std::max(.5, 2. * reach)),
    nx(int(std::ceil(grid.width() * grid.resolution() / tile))),
    ny(int(std::ceil(grid.height() * grid.resolution() / tile)))
  {
    if (nx <= 0 || ny <= 0 || std::int64_t(nx) * ny > 1000000) {return;}
    index.resize(std::size_t(nx) * ny);
    struct Span {int a, b, first, last;};
    std::vector<Span> spans;
    std::unordered_map<std::uint64_t, int> prev, next;
    const int w = static_cast<int>(grid.width()), h = static_cast<int>(grid.height());
    for (int y = 0; y < h && !run.stop(); ++y) {
      next.clear();
      for (int x = 0; x < w; ) {
        if (!grid.occupied(x, y)) {++x;continue;}
        const int a = x;
        while (x < w && grid.occupied(x, y)) {++x;}
        const auto key = (std::uint64_t(a) << 32) | std::uint32_t(x);
        const auto prior = prev.find(key);
        if (prior != prev.end()) {
          spans[prior->second].last = y + 1;next[key] = prior->second;
        } else {
          if (spans.size() >= 100000) {return;}
          next[key] = int(spans.size());spans.push_back({a, x, y, y + 1});
        }
      }
      prev.swap(next);
    }
    const double res = grid.resolution();
    for (const auto & s:spans) {
      const int id = int(boxes.size());
      boxes.push_back(
        {origin.x + (s.a + s.b) * .5 * res, origin.y + (s.first + s.last) * .5 * res,
          (s.b - s.a) * .5 * res, (s.last - s.first) * .5 * res});
      for (int j = int(s.first * res / tile); j <= std::min(ny - 1, int(s.last * res / tile));
        ++j)
      {
        for (int i = int(s.a * res / tile); i <= std::min(nx - 1, int(s.b * res / tile)); ++i) {
          index[j * nx + i].push_back(id);
        }
      }
    }
    ready = !run.stop();
  }

  bool clear(Pose2d p, Point half = {}, double pad = 0.) const
  {
    const double c = std::cos(p.yaw), s = std::sin(p.yaw), ac = std::abs(c), as = std::abs(s);
    const double l = hl + pad + 1e-10, b = hw + pad + 1e-10;
    const double dx = std::abs(half.x), dy = std::abs(half.y);
    const double rx = l * ac + b * as + dx, ry = l * as + b * ac + dy;
    const double x = p.x - origin.x, y = p.y - origin.y;
    if (x <= rx || y <= ry || x + rx >= grid.width() * grid.resolution() ||
      y + ry >= grid.height() * grid.resolution()) {return false;}
    const double along = std::abs(c * half.x + s * half.y), across = std::abs(
      c * half.y - s * half.x);
    for (int j = int((y - ry) / tile); j <= std::min(ny - 1, int((y + ry) / tile)); ++j) {
      for (int i = int((x - rx) / tile); i <= std::min(nx - 1, int((x + rx) / tile)); ++i) {
        for (int id:index[j * nx + i]) {
          const auto & o = boxes[id];const double ox = p.x - o.x, oy = p.y - o.y;
          if (std::abs(ox) > rx + o.hx || std::abs(oy) > ry + o.hy) {continue;}
          if (std::abs(c * ox + s * oy) > l + along + ac * o.hx + as * o.hy ||
            std::abs(c * oy - s * ox) > b + across + as * o.hx + ac * o.hy) {continue;}
          if (std::abs(ox * half.y - oy * half.x) >
            l * across + b * along + o.hx * dy + o.hy * dx)
          {
            continue;
          }
          return false;
        }
      }
    }
    return true;
  }
  void gaps(Pose2d p, double margin, std::vector<FootprintGap>& out) const
  {
    const double c=std::cos(p.yaw), s=std::sin(p.yaw), ac=std::abs(c), as=std::abs(s);
    const auto sign=[](double x){return double((x>0.)-(x<0.));};
    const double rx=hl*ac+hw*as, ry=hl*as+hw*ac;
    const double gx=hl*sign(c)*s-hw*sign(s)*c, gy=hw*sign(c)*s-hl*sign(s)*c;
    const double x=p.x-origin.x, y=p.y-origin.y;
    auto near=[&](FootprintGap g){if(g.value<margin)out.push_back(g);};
    near({x-rx,1,0,gx}); near({grid.width()*grid.resolution()-x-rx,-1,0,gx});
    near({y-ry,0,1,gy}); near({grid.height()*grid.resolution()-y-ry,0,-1,gy});
    const int left=std::clamp(int((x-rx-margin)/tile),0,nx-1);
    const int bottom=std::clamp(int((y-ry-margin)/tile),0,ny-1);
    const int right=std::clamp(int((x+rx+margin)/tile),0,nx-1);
    const int top=std::clamp(int((y+ry+margin)/tile),0,ny-1);
    for(int j=bottom;j<=top;++j)for(int i=left;i<=right;++i){
      for(int id:index[j*nx+i]){
        const auto& o=boxes[id];
        // The same merged rectangle may be indexed by several neighbouring tiles.
        if(i>left && o.x-o.hx<origin.x+i*tile-1e-9)continue;
        if(j>bottom && o.y-o.hy<origin.y+j*tile-1e-9)continue;
        const double dx=p.x-o.x, dy=p.y-o.y;
        const double ax=std::abs(dx)-rx-o.hx, ay=std::abs(dy)-ry-o.hy;
        if(std::max(ax,ay)>=margin)continue;
        const double a=c*dx+s*dy, b=c*dy-s*dx;
        const double along=std::abs(a)-hl-ac*o.hx-as*o.hy;
        const double across=std::abs(b)-hw-as*o.hx-ac*o.hy;
        if(std::max(along,across)>=margin)continue;
        FootprintGap g{ax,sign(dx),0.,gx};
        if(ay>g.value)g={ay,0.,sign(dy),gy};
        if(along>g.value)g={along,sign(a)*c,sign(a)*s,sign(a)*b+o.hx*sign(c)*s-o.hy*sign(s)*c};
        if(across>g.value)g={across,-sign(b)*s,sign(b)*c,-sign(b)*a-o.hx*sign(s)*c+o.hy*sign(c)*s};
        out.push_back(g);
      }
    }
  }
  double body_radius()const {return reach;}
  bool ready{};

private:
  const GridSnapshot & grid;
  Point origin;
  double hl, hw, reach, tile;
  int nx, ny;
  std::vector<Box> boxes;
  std::vector<std::vector<int>> index;
};

struct Move { Mode mode; double length, turn; double offset{}; };
Pose2d along(Pose2d p, const Move & m, double u)
{
  const double angle = m.turn * u, mid = p.yaw + m.offset + .5 * angle;
  const double ds = std::abs(angle) <
    1e-10 ? m.length * u : 2. * m.length * std::sin(.5 * angle) / m.turn;
  return {p.x + ds * std::cos(mid), p.y + ds * std::sin(mid), p.yaw + angle};
}
bool edge_clear(const BodySweep & map, Pose2d from, const Move & edge)
{
  const int steps = std::max(1, int(std::ceil(std::abs(edge.turn) / .12)));
  const double half_angle = .5 * std::abs(edge.turn) / steps;
  // Bound the vertex motion about each middle heading and the arc's sagitta.
  const double pad = map.body_radius() * half_angle +
    (edge.turn !=
    0. ? std::abs(edge.length / edge.turn) * 2. * std::pow(std::sin(half_angle / 2.), 2) : 0.);
  auto a = from;
  for (int i = 1; i <= steps; ++i) {
    const auto b = along(from, edge, double(i) / steps);
    if (!map.clear(
        {(a.x + b.x) / 2., (a.y + b.y) / 2., (a.yaw + b.yaw) / 2.},
        {(b.x - a.x) / 2., (b.y - a.y) / 2.}, pad))
    {
      if (half_angle < .001 || !map.clear(a) || !map.clear(b)) {return false;}
      const Move half{edge.mode, edge.length / (2 * steps), edge.turn / (2 * steps), edge.offset};
      if (!edge_clear(map, a, half) || !edge_clear(map, along(a, half, 1.), half)) {return false;}
    }
    a = b;
  }
  return true;
}
struct Leg {Mode mode;Pose2d start, end;Route path;};

// Tangents at both ends of an A arc point along forward travel.
struct Arc
{
  Point p0, p1, p2, p3;
  Point at(double u)const
  {
    const double v = 1. - u;
    return {v * v * v * p0.x + 3. * v * v * u * p1.x + 3. * v * u * u * p2.x + u * u * u * p3.x,
        v * v * v * p0.y + 3. * v * v * u * p1.y + 3. * v * u * u * p2.y + u * u * u * p3.y};
  }
};
Arc forward_arc(Pose2d a, Pose2d b)
{
  const double d = std::hypot(b.x - a.x, b.y - a.y);
  const double angle = delta(a.yaw, b.yaw);
  const double t = d / (3. * std::pow(std::cos(angle / 4.), 2));
  return {{a.x, a.y}, {a.x + t * std::cos(a.yaw), a.y + t * std::sin(a.yaw)},
    {b.x - t * std::cos(b.yaw), b.y - t * std::sin(b.yaw)}, {b.x, b.y}};
}
double arc_length(
  const BodySweep & check, const Arc & arc, Pose2d a, Pose2d b, double radius,
  Route * path = nullptr)
{
  const double d = std::hypot(b.x - a.x, b.y - a.y);
  if (d < 1e-4) {return 0.;}
  const int samples = std::max(4, int(std::ceil(d / .09)));
  Point previous = arc.p0;double prior_yaw = a.yaw, last_length = 0., length = 0.;
  if (path) {path->push_back(previous);}
  for (int i = 1; i <= samples; ++i) {
    const auto next = arc.at(double(i) / samples);
    const double dx = next.x - previous.x, dy = next.y - previous.y;
    const double ds = std::hypot(dx, dy), yaw = std::atan2(dy, dx);
    if (ds < 1e-8 || 2. * std::abs(delta(prior_yaw, yaw)) > (ds + last_length) * .997 / radius) {
      return 0.;
    }
    if (!check.clear(
        {(next.x + previous.x) / 2., (next.y + previous.y) / 2., yaw}, {dx / 2., dy / 2.},
        .5 * ds * check.body_radius() / radius + .0001)) {return 0.;}
    length += ds;prior_yaw = yaw;last_length = ds;previous = next;
    if (path) {path->push_back(next);}
  }
  return 2. * std::abs(delta(prior_yaw, b.yaw)) <= last_length * .997 / radius ? length : 0.;
}

struct Station {Point p;std::vector<double> angles;double s;};
void add_angle(Station & s, double yaw)
{
  if (std::none_of(
      s.angles.begin(), s.angles.end(), [&](double a) {
        return std::abs(delta(a, yaw)) < 1e-6;
      }))
  {
    s.angles.push_back(yaw);
  }
}
using Stations = std::vector<Station>;
Stations passage_stations(const Request & r, const Plan & guide)
{
  Stations stations;
  auto add = [&](Point p, double yaw) {
      if (stations.empty() || distance(stations.back().p, p) > 1e-6) {
        const double s = stations.empty() ? 0. : stations.back().s + distance(stations.back().p, p);
        stations.push_back({p, {}, s});
      }
      add_angle(stations.back(), yaw);
    };
  for (const auto & ph:guide.phases) {
    if (ph.kind != Kind::Motion) {continue;}
    for (std::size_t k = 0; k < ph.pieces.size(); ++k) {
      const auto & q = ph.pieces[k];
      const int n = std::max(
        1, int(std::ceil(
          std::hypot(q.x.back() - q.x.front(), q.y.back() - q.y.front()) /
          std::max(.28, .55 * r.limits.radius))));
      for (int i = 0; i <= n; ++i) {
        const auto point = evaluate_geometry(r, ph, (k + double(i) / n) / ph.pieces.size());
        add({point.reference.x, point.reference.y}, point.bodies[0].pose.yaw);
      }
    }
  }
  for (std::size_t i = 0; i < stations.size(); ++i) {
    auto & st = stations[i];const auto observed = st.angles;
    for (double a:observed) {
      add_angle(st, a + pi);
    }
    std::vector<double> tangents;
    for (int step:{-2, -1, 1, 2}) {
      const int j = int(i) + step;if (j < 0 || j >= int(stations.size())) {continue;}
      const auto p = step < 0 ? stations[j].p : st.p, q = step < 0 ? st.p : stations[j].p;
      const double a = std::atan2(q.y - p.y, q.x - p.x);
      add_angle(st, a);
      if (std::abs(step) == 1) {tangents.push_back(a);}
    }
    if (tangents.size() == 2) {add_angle(st, tangents[0] + .5 * delta(tangents[0], tangents[1]));}
  }
  return stations;
}

std::optional<Phase> exact_arc(const Request & r, const Leg & l, const Run & run, int gear = 1)
{
  auto from = l.start;
  auto to = l.end;
  if (gear < 0) {
    from.yaw += pi;
    to.yaw += pi;
  }
  auto arc = forward_arc(from, to);
  auto elevate = [](double a, double b, double c, double d) {
      return Quintic{{a, .4 * a + .6 * b, .1 * a + .6 * b + .3 * c, .3 * b + .6 * c + .1 * d,
      .6 * c + .4 * d, d}};
    };
  Phase phase;phase.mode = Mode::A;phase.gear.fill(gear);
  phase.heading0.fill(l.start.yaw);phase.heading1.fill(l.end.yaw);
  Piece q;q.x = elevate(arc.p0.x, arc.p1.x, arc.p2.x, arc.p3.x);
  q.y = elevate(arc.p0.y, arc.p1.y, arc.p2.y, arc.p3.y);phase.pieces = {q};
  phase.duration = std::max(
    .3, std::hypot(
      l.end.x - l.start.x,
      l.end.y - l.start.y) / r.limits.speed);
  phase.cruise_ramp_fraction = .125;
  const auto fit = retime_selected(r, Plan{{phase}}, run);
  if (fit.plan) {return fit.plan->phases.back();}
  return {};
}
bool fit_forward_legs(
  const Request & r, const std::vector<Leg> & legs, std::size_t first, std::size_t end,
  const Run & run, Plan & output)
{
  for (std::size_t i = first; i < end; ) {
    std::size_t after = end;
    bool solved = false;
    while (i < after && !run.stop()) {
      auto local = r;const auto a = legs[i].start, b = legs[after - 1].end;
      local.start = {a, uniform_vehicle_slots(a.yaw)};
      local.goal = {b, uniform_vehicle_slots(b.yaw)};
      Route route{{a.x, a.y}};
      for (std::size_t j = i; j < after; ++j) {
        route.insert(route.end(), std::next(legs[j].path.begin()), legs[j].path.end());
      }
      if (auto fit = single_forward_fit(local, route, run)) {
        for (auto & ph:fit->phases) {
          if (ph.kind == Kind::Motion) {
            append_motion(r, output, std::move(ph));
          }
        }
        solved = true;break;
      }
      if (after == i + 1) {
        if (auto ph = exact_arc(local, legs[i], run)) {
          append_motion(r, output, std::move(*ph));solved = true;
        }
        break;
      }
      after -= std::max(std::size_t(1), (after - i) / 4);
    }
    if (!solved) {return false;}
    i = after;
  }
  return true;
}
// Reuse the swept spatial path and certify the recomputed wheel timing.
void tighten_clock(const Request & r, Plan & result, const Run & run)
{
  Plan fast = result;
  for (auto & ph:fast.phases) {
    if (ph.kind != Kind::Motion || ph.mode == Mode::O || !run.geometry || run.stop()) {
      continue;
    }
    const double initial = ph.duration;
    double best = initial, best_ramp = ph.cruise_ramp_fraction;
    for (double ramp:{ph.cruise_ramp_fraction, 0., .0625}) {
      if (ph.mode == Mode::S && ramp != 0.) {continue;}
      ph.cruise_ramp_fraction = ramp;ph.duration = best;
      const auto timing = run.geometry->check_timing(r, ph, run.end, run.cancel);
      if (!timing.audit.executable) {continue;}
      double lo = std::max(r.limits.min_motion_duration, .3 * best), hi = best;
      for (int k = 0; k < 7 && hi - lo > .08 && !run.stop(); ++k) {
        ph.duration = (lo + hi) / 2.;
        if (run.geometry->check_timing(r, ph, run.end, run.cancel).audit.executable) {
          hi = ph.duration;best = hi;best_ramp = ramp;
        } else {lo = ph.duration;}
      }
    }
    ph.duration = best;ph.cruise_ramp_fraction = best_ramp;
  }
  if (duration(fast) + .01 < duration(result) &&
    certify(r, fast, run.end, run.cancel).executable) {result = std::move(fast);}
}

std::optional<Plan> fit_passage(
  const Request & r, const std::vector<Leg> & raw, const Run & run,
  const BodySweep & checker)
{
  if (!checker.ready) {return std::nullopt;}
  // Fit a whole span with forward A whenever it can replace intermediate stops.
  // A required stopped turn may move to either endpoint of that span.
  struct Link {double cost{std::numeric_limits<double>::infinity()};int point{-1}, mode{};
    bool shortcut{};std::optional<Pose2d> pivot;};
  std::vector<std::array<Link, 3>> labels(raw.size() + 1);
  labels[0][0].cost = 0.;
  for (std::size_t i = 0; i < raw.size(); ++i) {
    const auto a = raw[i].start;
    const auto offer = [&](std::size_t j, Mode mode, double price, bool shortcut,
        std::optional<Pose2d> pivot = std::nullopt) {
        auto & best = labels[j][int(mode)];
        const Mode entry = pivot ? (mode == Mode::A ? Mode::S : Mode::A) : mode;
        for (int m = 0; m < 3; ++m) {
          const double cost = labels[i][m].cost + price + ((i && m != int(entry)) ? 8. : 0.);
          if (cost < best.cost) {best = {cost, int(i), m, shortcut, pivot};}
        }
      };
    const auto b = raw[i].end;
    const double d = std::hypot(b.x - a.x, b.y - a.y), turn = std::abs(delta(a.yaw, b.yaw));
    const auto price = [&](double len, double angle) {return 1.55 * len + .8 + 2. * angle;};
    const double rear = std::max(0., -(b.x - a.x) * std::cos(a.yaw) - (b.y - a.y) * std::sin(a.yaw));
    offer(
      i + 1, raw[i].mode, raw[i].mode == Mode::A ? price(d, turn) : raw[i].mode == Mode::O ?
      8. * d + 2.5 + 55. * rear : 3.5 + turn / r.limits.spin_speed, false);
    bool auxiliary = raw[i].mode != Mode::A;
    for (std::size_t j = i + 2; j <= raw.size(); ++j) {
      if (run.stop()) {return std::nullopt;}
      auxiliary = auxiliary || raw[j - 1].mode != Mode::A;
      const auto dest = raw[j - 1].end;
      const double bearing = std::atan2(dest.y - a.y, dest.x - a.x);
      const double entry_error = std::abs(delta(a.yaw, bearing)),
        exit_error = std::abs(delta(dest.yaw, bearing));
      if (entry_error < 1.55 && exit_error < 1.55) {
        double len = arc_length(checker, forward_arc(a, dest), a, dest, r.limits.radius);
        if (len > 0.) {offer(j, Mode::A, price(len, std::abs(delta(a.yaw, dest.yaw))), true);}
      }
      if (!auxiliary || std::hypot(a.x - dest.x, a.y - dest.y) < .25) {continue;}
      for (bool spin_first:{false, true}) {
        if ((spin_first ? exit_error : entry_error) > 1.48) {continue;}
        for (double factor:{1., 0.}) {
          auto from = a, to = dest;
          auto & pivot = spin_first ? from : to;
          pivot.yaw = bearing + factor * delta(spin_first ? dest.yaw : a.yaw, bearing);
          const double rotation = delta(pivot.yaw, spin_first ? a.yaw : dest.yaw);
          if (std::abs(rotation) < 1e-5) {continue;}
          const auto len = arc_length(checker, forward_arc(from, to), from, to, r.limits.radius);
          if (len <= 0. || !edge_clear(checker, pivot, {Mode::S, 0., rotation})) {continue;}
          const double cost = price(len, std::abs(delta(from.yaw, to.yaw))) + 8. + 3.5 + std::abs(
            rotation) / r.limits.spin_speed;
          offer(j, spin_first ? Mode::A : Mode::S, cost, true, pivot);
        }
      }
    }
  }
  auto & last = labels.back();
  int mode = std::min_element(
    last.begin(), last.end(), [](const Link & a, const Link & b) {
      return a.cost < b.cost;
    }) - last.begin();
  std::vector<Leg> legs;
  for (int j = int(raw.size()); j > 0; ) {
    const auto link = labels[j][mode];if (link.point < 0) {return std::nullopt;}
    if (link.shortcut) {
      auto a = raw[link.point].start, b = raw[j - 1].end;
      const auto source = a;
      if (link.pivot && mode == int(Mode::S)) {
        legs.push_back({Mode::S, *link.pivot, b, {}});b = *link.pivot;
      } else if (link.pivot) {a = *link.pivot;}
      Leg l{Mode::A, a, b, {}};
      arc_length(checker, forward_arc(a, b), a, b, r.limits.radius, &l.path);
      legs.push_back(std::move(l));
      if (link.pivot && mode == int(Mode::A)) {legs.push_back({Mode::S, source, a, {}});}
    } else {legs.push_back(raw[j - 1]);}
    mode = link.mode;j = link.point;
  }
  std::reverse(legs.begin(), legs.end());
  Plan result;
  for (std::size_t i = 0; i < legs.size(); ) {
    if (run.stop()) {return std::nullopt;}
    const auto & leg = legs[i];const auto a = leg.start;auto b = leg.end;
    std::size_t end = i + 1;
    if (leg.mode == Mode::A) {
      while (end < legs.size() && legs[end].mode == Mode::A) {++end;}
      if (!fit_forward_legs(r, legs, i, end, run, result)) {return std::nullopt;}
    } else if (leg.mode == Mode::S) {
      Sample stopped;stopped.reference = a;stopped.bodies[0].pose = a;
      auto ph = stationary_spin(r, stopped, uniform_vehicle_slots(b.yaw));
      append_motion(r, result, std::move(ph));
    } else {
      const double steer = std::atan2(b.y - a.y, b.x - a.x);
      while (end < legs.size() && legs[end].mode == Mode::O &&
        std::abs(delta(steer, std::atan2(legs[end].end.y - b.y, legs[end].end.x - b.x))) < 1e-6)
      {
        b = legs[end++].end;
      }
      const double forward = (b.x - a.x) * std::cos(a.yaw) + (b.y - a.y) * std::sin(a.yaw);
      // A rearward insertion with nearly collinear end tangents can use the
      // longitudinal wheels directly. Check the new curved path and its gear.
      if (r.allow_reverse && forward < -.05 &&
        std::abs(delta(steer, a.yaw + pi)) < pi / 9.) {
        auto local = r;
        local.start = {a, uniform_vehicle_slots(a.yaw)};
        local.goal = {b, uniform_vehicle_slots(b.yaw)};
        if (auto reverse = exact_arc(local, {Mode::A, a, b, {}}, run, -1)) {
          append_motion(r, result, std::move(*reverse));
          i = end;
          continue;
        }
      }
      auto ph = straight_motion(r, a, b, forward < -1e-8 ? -1 : 1);
      ph.mode = Mode::O;ph.heading0[0] = ph.heading1[0] = a.yaw;
      time_linear_phase(
        ph, std::hypot(b.x - a.x, b.y - a.y),
        std::min(
          r.limits.speed,
          r.limits.high_steer_speed > 0. ? r.limits.high_steer_speed : r.limits.speed),
        r.limits.acceleration, r.limits.jerk, r.limits.min_motion_duration);
      append_motion(r, result, std::move(ph));
    }
    i = end;
  }
  if (result.phases.empty() || !certify(r, result, run.end, run.cancel).executable) {return {};}
  tighten_clock(r, result, run);
  return result;
}

} // namespace

static void refine_junctions(const Request & r, Plan & plan, const Run & run, bool standalone)
{
  if(run.stop() || !r.grid || r.vehicles.size()!=1 || r.cargo ||
     std::any_of(plan.phases.begin(),plan.phases.end(),[](const Phase& p){return p.kind==Kind::Hold;}))return;
  SeedGeometry geometry(r);
  const Run fit{run.end,run.cancel,&geometry};
  // Compare against an already retimed incumbent: removing a stop must not
  // slow the whole cruise down to the speed of its sharpest bend.
  tighten_clock(r,plan,fit);
  std::vector<Phase> motions;
  for(const auto& p:plan.phases)if(p.kind==Kind::Motion)motions.push_back(p);
  const auto drive=[](const Phase& p){return p.mode==Mode::A;};
  if((standalone?motions.size()<2:std::count_if(motions.begin(),motions.end(),drive)<2) || fit.stop())return;
  BodySweep map(r,fit);
  if(!map.ready)return;
  const NearbyGaps nearby=[&](Pose2d p,double pad,std::vector<FootprintGap>& gaps){map.gaps(p,pad,gaps);};
  const auto join=[&](std::size_t first,std::size_t last){
    Route guide;
    for(std::size_t i=first;i<=last;++i){
      if(!drive(motions[i]) && !(standalone && motions[i].mode==Mode::O))continue;
      const auto& motion=motions[i];
      for(std::size_t span=0;span<motion.pieces.size();++span){
        const auto& piece=motion.pieces[span];
        double upper=0.;
        for(std::size_t k=1;k<piece.x.size();++k){
          upper+=std::hypot(piece.x[k]-piece.x[k-1],piece.y[k]-piece.y[k-1]);
        }
        const int count=std::max(4,int(std::ceil(upper/.055)));
        for(int j=0;j<=count;++j){
          const double station=(span+double(j)/count)/motion.pieces.size();
          const auto pose=evaluate_geometry(r,motion,station).reference;
          const Point p{pose.x,pose.y};
          if(guide.empty() || distance(guide.back(),p)>1e-7)guide.push_back(p);
        }
      }
    }
    auto local=r;
    const auto a=evaluate_geometry(r,motions[first],0.).bodies[0].pose;
    const auto b=evaluate_geometry(r,motions[last],1.).bodies[0].pose;
    local.start={a,uniform_vehicle_slots(a.yaw)}; local.goal={b,uniform_vehicle_slots(b.yaw)};
    std::optional<Plan> best;
    for(bool adaptive:{false,true}){
      auto p=rolling_junction(local,guide,motions[first].gear[0],nearby,fit,adaptive);
      if(!p || !geometry.sweep(*p,fit.end,fit.cancel).executable)continue;
      auto solved=retime_selected(local,Plan{{std::move(*p)}},fit);
      if(!solved.plan)continue;
      tighten_clock(local,*solved.plan,fit);
      Plan candidate;
      for(std::size_t i=0;i<first;++i)append_motion(r,candidate,motions[i]);
      append_motion(r,candidate,solved.plan->phases.back());
      for(std::size_t i=last+1;i<motions.size();++i)append_motion(r,candidate,motions[i]);
      if(duration(candidate)<=duration(plan)+1e-7 && (standalone || prefer_single_passage(candidate,plan)) &&
         (!best || duration(candidate)<duration(*best)) &&
         certify(r,candidate,fit.end,fit.cancel).executable)best=std::move(candidate);
    }
    if(!best)return false;
    plan=std::move(*best);motions.clear();
    for(const auto& p:plan.phases)if(p.kind==Kind::Motion)motions.push_back(p);
    return true;
  };
  // Fix same-gear stops before trying to absorb stationary turns. If a full
  // block does not fit, a shorter rolling joint may still be certified.
  for(std::size_t i=0;i+1<motions.size() && !fit.stop();++i){
    if(!drive(motions[i]))continue;
    std::size_t end=i+1;
    while(end<motions.size() && drive(motions[end]) && motions[end].gear[0]==motions[i].gear[0])++end;
    for(std::size_t j=end;j-- >i+1 && !fit.stop();)if(join(i,j))break;
  }
  if(standalone){
    // A near-longitudinal oblique leg may fit into an adjacent rolling A
    // phase. Replace both shapes, never splice unmatched wheel boundaries.
    for(std::size_t i=0;i+1<motions.size() && !fit.stop();++i){
      const auto& a=motions[i];
      const auto& b=motions[i+1];
      if(a.gear[0]!=b.gear[0] || !((drive(a)&&b.mode==Mode::O)||(drive(b)&&a.mode==Mode::O)))continue;
      const auto& oblique=drive(a)?b:a;
      if(std::abs(evaluate_geometry(r,oblique,.5).bodies[0].oblique_angle)<.45)
        join(i,i+1);
    }
    // A very short backtrack may be replaced by a different, single-gear
    // spline. A failed full sweep or clock proof leaves both real stops.
    for(std::size_t i=1;i+1<motions.size() && !fit.stop();++i){
      const auto& middle=motions[i];
      if(!drive(middle)||!drive(motions[i-1])||!drive(motions[i+1])||
        motions[i-1].gear[0]!=motions[i+1].gear[0]||middle.gear[0]==motions[i-1].gear[0])continue;
      const auto a=evaluate_geometry(r,middle,0.).reference;
      const auto b=evaluate_geometry(r,middle,1.).reference;
      if(std::hypot(a.x-b.x,a.y-b.y)<.4*r.limits.radius)join(i-1,i+1);
    }
  }
  // Resolve the smallest heading discontinuities first, preserving both
  // endpoint poses, necessary gear handoffs and real lateral parking motions.
  while(!fit.stop()){
    std::vector<std::pair<double,std::size_t>> turns;
    for(std::size_t i=1;i+1<motions.size();++i){
      const auto& p=motions[i];
      if(p.mode==Mode::S && drive(motions[i-1]) && drive(motions[i+1]) &&
         motions[i-1].gear[0]==motions[i+1].gear[0])
        turns.emplace_back(std::abs(delta(p.heading0[0],p.heading1[0])),i);
    }
    std::sort(turns.begin(),turns.end());
    bool joined=false;
    for(const auto& turn:turns){
      const auto i=turn.second;
      if(fit.stop())break;
      if(join(i-1,i+1)){joined=true;break;}
    }
    if(!joined)break;
  }
}

void refine_passage_junctions(const Request& r,Plan& plan,const Run& run)
{
  refine_junctions(r,plan,run,false);
}

void refine_standalone_junctions(const Request& r,Plan& plan,const Run& run)
{
  refine_junctions(r,plan,run,true);
}

// Expand the same forward Ackermann primitives from both boundaries. The goal
// tree traverses those edges in reverse for search only. Every emitted edge is
// driven forward. A stopped boundary spin can expose the entrance of a bay.
std::optional<Plan> forward_trees(
  const Request & r, const Run & run,
  const std::function<double(Pose2d, bool)> & remaining)
{
  BodySweep map(r, run);
  const double radius = r.limits.radius, step = std::clamp(radius * .36, .22, .48);
  if (!map.ready || run.stop()) {return std::nullopt;}
  auto start = r.start.reference, goal = r.goal.reference;
  start.yaw = r.start.heading[0];
  const bool constrained = r.goal.constrain_heading[0] || r.goal.constrain_reference_yaw;
  if (r.goal.constrain_heading[0]) {goal.yaw = r.goal.heading[0];}
  const Point origin = r.grid->origin();
  const double cell = step * .22;
  const int width = static_cast<int>(std::ceil(r.grid->width() * r.grid->resolution() / cell)) + 2;
  const int height = static_cast<int>(std::ceil(r.grid->height() * r.grid->resolution() / cell)) +
    2;
  const auto key = [&](Pose2d p) {
      int angle = int(std::lround(std::remainder(p.yaw, 2 * pi) * 72 / (2 * pi)));
      return (std::int64_t((angle + 72) % 72) * height +
             int(std::lround((p.y - origin.y) / cell))) * width +
             int(std::lround((p.x - origin.x) / cell));
    };
  const double bin_size = 1.25 * radius;
  const int bins_x = int(std::ceil(width * cell / bin_size)) + 1;
  const auto bin = [&](Pose2d p) {
      return std::pair{int((p.x - origin.x) / bin_size), int((p.y - origin.y) / bin_size)};
    };
  struct Node {Pose2d p;int parent;double cost, bend;Mode mode{Mode::A};};
  struct Tree
  {
    std::vector<Node> nodes;
    std::unordered_map<std::int64_t, int> best;
    std::unordered_map<int, std::vector<int>> nearby;
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>,
      std::greater<>> open;
  };
  std::array<Tree, 2> trees;
  const auto insert = [&](int side, Node n) {
      auto & t = trees[side];int id = static_cast<int>(t.nodes.size());
      t.best[key(n.p) * 3 + int(n.mode)] = id;t.nodes.push_back(n);
      auto [x, y] = bin(n.p);t.nearby[y * bins_x + x].push_back(id);
      t.open.emplace(n.cost + 3.2 * remaining(n.p, side != 0), id);
    };
  for (int side:{0, 1}) {
    const auto base = side ? goal : start;
    for (int h = 0; h < 16; ++h) {
      auto p = base;p.yaw += delta(0., h * pi / 8.);
      double turn = delta(base.yaw, p.yaw);
      if (!map.clear(p) ||
        ((side == 0 || constrained) && !edge_clear(map, base, {Mode::S, 0., turn}))) {continue;}
      insert(side, {p, -1, (h && (!side || constrained)) ? 2.4 + 1.2 * std::abs(turn) : 0., 0.});
    }
  }
  SeedGeometry geometry(r);
  std::optional<Plan> best;
  auto stop = run.end;double estimated_best = std::numeric_limits<double>::infinity();
  std::size_t polls = 0;
  while (!run.stop() && Clock::now() < stop) {
    const int side = polls++ % 2;
    auto & tree = trees[side];auto & other = trees[1 - side];
    if (tree.nodes.size() > 250000) {break;}
    if (tree.open.empty()) {if (other.open.empty()) {break;} continue;}
    const int id = tree.open.top().second;tree.open.pop();
    const auto n = tree.nodes[id];if (tree.best[key(n.p) * 3 + int(n.mode)] != id) {continue;}
    const auto [x, y] = bin(n.p);
    // Limits repeated fits of almost identical bridges while keeping newly
    // discovered cheaper connections eligible for certification.
    struct Bridge {double cost;int other_id;Pose2d a, b;};
    std::vector<Bridge> bridges;
    for (int dy = -2; dy <= 2; ++dy) {
      for (int dx = -2; dx <= 2; ++dx) {
        auto bucket = other.nearby.find((y + dy) * bins_x + x + dx);
        if (bucket == other.nearby.end()) {continue;}
        const auto & ids = bucket->second;
        const auto stride = std::max<std::size_t>(1, ids.size() / 28);
        for (std::size_t k = 0; k < ids.size(); k += stride) {
          const int oid = ids[k];const auto & m = other.nodes[oid];
          if (other.best[key(m.p) * 3 + int(m.mode)] != oid) {continue;}
          const auto a = side ? m.p : n.p, b = side ? n.p : m.p;
          const double len = std::hypot(b.x - a.x, b.y - a.y);
          if (len < .12 || len > 3.3 * radius) {continue;}
          const double bearing = std::atan2(b.y - a.y, b.x - a.x);
          if (std::abs(delta(a.yaw, bearing)) > 1.45 || std::abs(delta(b.yaw, bearing)) > 1.45 ||
            std::abs(delta(a.yaw, b.yaw)) * radius > 1.2 * len) {continue;}
          const double cost = n.cost + m.cost + len;
          if (cost > estimated_best * .999) {continue;}
          bridges.push_back({cost, oid, a, b});
        }
      }
    }
    std::sort(
      bridges.begin(), bridges.end(), [](const Bridge & a, const Bridge & b) {
        return a.cost < b.cost;
      });
    for (const auto & edge:bridges) {
      if (run.stop()) {break;}
      Leg mid{Mode::A, edge.a, edge.b, {}};
      if (!arc_length(map, forward_arc(edge.a, edge.b), edge.a, edge.b, radius, &mid.path)) {
        continue;
      }
      std::vector<Leg> legs;
      auto add = [&](Pose2d a, Pose2d b, Mode mode) {
          if (mode != Mode::A) {legs.push_back({mode, a, b, {{a.x, a.y}, {b.x, b.y}}});return;}
          Leg l{Mode::A, a, b, {}};
          const auto arc = forward_arc(a, b);
          for (int j = 0; j <= 6; ++j) {
            l.path.push_back(arc.at(double(j) / 6.));
          }
          legs.push_back(std::move(l));
        };
      int f = side ? edge.other_id : id, g = side ? id : edge.other_id;
      for (; trees[0].nodes[f].parent >= 0; f = trees[0].nodes[f].parent) {
        const auto & next = trees[0].nodes[f];add(trees[0].nodes[next.parent].p, next.p, next.mode);
      }
      const auto depart = trees[0].nodes[f].p;
      if (std::abs(delta(start.yaw, depart.yaw)) > 1e-7) {
        legs.push_back({Mode::S, start, depart, {}});
      }
      std::reverse(legs.begin(), legs.end());legs.push_back(std::move(mid));
      for (; trees[1].nodes[g].parent >= 0; g = trees[1].nodes[g].parent) {
        const auto & before = trees[1].nodes[g];add(
          before.p, trees[1].nodes[before.parent].p,
          before.mode);
      }
      const auto arrive = trees[1].nodes[g].p;
      if (constrained && std::abs(delta(arrive.yaw, goal.yaw)) > 1e-7) {
        legs.push_back({Mode::S, arrive, goal, {}});
      }
      if (auto plan =
        fit_passage(
          r, legs,
          Run{std::min(run.end, Clock::now() + std::chrono::milliseconds(190)), run.cancel,
            &geometry}, map))
      {
        if (!best || prefer_single_passage(*plan, *best)) {
          best = std::move(*plan);
          stop = std::min(stop, Clock::now() + std::chrono::milliseconds(300));
        }
        estimated_best = std::min(estimated_best, edge.cost);
      }
      break;
    }
    int feasible = 0;
    for (double bend:{0., -.5, .5, -.92, .92}) {
      const double ds = side ? -step : step;
      const Move m{Mode::A, ds, ds * bend / radius};const auto next = along(n.p, m, 1.);
      const double cost = n.cost + step * (1. + .09 * std::abs(bend)) + .09 * radius * std::abs(
        bend - n.bend);
      const auto prior = tree.best.find(key(next) * 3 + int(Mode::A));
      if (prior != tree.best.end() && tree.nodes[prior->second].cost <= cost + 1e-9) {continue;}
      if (edge_clear(map, n.p, m)) {insert(side, {next, id, cost, bend});++feasible;}
    }
    if (feasible < 2 || n.parent < 0) {
      const auto extend = [&](Move m, double price) {
          const auto next = along(n.p, m, 1.);
          const double cost = n.cost + price;
          const auto prior = tree.best.find(key(next) * 3 + int(m.mode));
          if (prior != tree.best.end() && tree.nodes[prior->second].cost <= cost + 1e-7) {return;}
          if (edge_clear(map, n.p, m)) {insert(side, {next, id, cost, 0., m.mode});}
        };
      if (n.mode != Mode::S) {
        for (int k = 0; k < 8; ++k) {
          const double turn = delta(n.p.yaw, k * pi / 4);
          if (std::abs(turn) > .12) {extend({Mode::S, 0., turn}, 3.8 + 1.1 * std::abs(turn));}
        }
      }
      for (double steer:{pi / 2., -pi / 2., pi / 4., -pi / 4.}) {
        const double ds = (side ? -1. : 1.) * .7 * step;
        extend({Mode::O, ds, 0., steer}, std::abs(ds) * 4.5 + (n.mode == Mode::O ? .2 : 3.8));
      }
    }
  }
  return best;
}

// Search the ordered corridor in (station, lateral position, heading, incoming
// mode). A, O and S have distinct swept geometry and switching costs.
static std::optional<Plan> solve_passage_stations(
  const Request & r, Stations points,
  const Run & run)
{
  if (run.stop() || !r.grid || r.cargo || r.vehicles.size() != 1 || r.vehicles[0][0] != 0. ||
    r.vehicles[0][1] != 0.) {return std::nullopt;}

  if (points.size() < 2 || points.size() > 768) {return std::nullopt;}
  add_angle(points.front(), r.start.heading[0]);add_angle(points.back(), r.goal.heading[0]);
  BodySweep map(r, run);
  if (!map.ready) {return std::nullopt;}
  constexpr double inf = std::numeric_limits<double>::infinity();
  struct Record {double cost{std::numeric_limits<double>::infinity()};int parent{-1};Leg leg;};
  struct Node {Pose2d pose;std::array<int, 3> states;};
  std::vector<std::vector<Node>> nodes(points.size());
  struct Group {Point p;std::size_t first, last;};
  std::vector<std::vector<Group>> groups(points.size());
  std::vector<Record> records;
  // Put true lateral insertion/departure points on the neighbouring layers.
  // The RViz heading need not be an exact multiple of a lattice angle.
  std::vector<std::vector<Point>> boundary_points(points.size());
  for (bool tail:{false, true}) {
    const auto & q = tail ? r.goal : r.start;
    const double yaw = q.heading[0];
    for (double angle:{pi / 2., -pi / 2., pi / 4., -pi / 4., 0.}) {
      for (double offset:{.25, .55, .90, 1.25, 1.65}) {
        const double d = (tail ? -1. : 1.) * offset * r.vehicles.front()[2];
        const Point pos{q.reference.x + d * std::cos(yaw + angle), q.reference.y + d * std::sin(
            yaw + angle)};
        std::size_t id = 0;double nearest = .72 * r.limits.radius;
        for (std::size_t i = 1; i + 1 < points.size(); ++i) {
          const double along = tail ? points.back().s - points[i].s : points[i].s;
          if (along > 3. * r.limits.radius) {continue;}
          const double gap = distance(points[i].p, pos);
          if (gap < nearest) {id = i;nearest = gap;}
        }
        if (id) {boundary_points[id].push_back(pos);}
      }
    }
  }
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (run.stop() || records.size() > 350000) {return std::nullopt;}
    const auto & st = points[i];
    const auto prev = points[i == 0 ? 0 : i - 1].p,
      next = points[std::min(i + 1, points.size() - 1)].p;
    const double hint = std::atan2(next.y - prev.y, next.x - prev.x);
    std::vector<Point> locations{st.p};
    if (i > 0 && i + 1 < points.size()) {
      for (double shift:{-.8, -.45, -.22, -.10, .10, .22, .45, .8}) {
        const double d = shift * r.limits.radius;
        locations.push_back({st.p.x - std::sin(hint) * d, st.p.y + std::cos(hint) * d});
      }
      const double turn = std::abs(
        delta(
          std::atan2(st.p.y - prev.y, st.p.x - prev.x),
          std::atan2(next.y - st.p.y, next.x - st.p.x)));
      if (turn > .18) {
        for (double d:{.08, .18, .32}) {
          for (int n = 0; n < 8; ++n) {
            const double phi = n * pi / 4.;
            locations.push_back({st.p.x + d * std::cos(phi), st.p.y + d * std::sin(phi)});
          }
        }
      }
    }
    locations.insert(locations.end(), boundary_points[i].begin(), boundary_points[i].end());
    for (const auto pos:locations) {
      const auto first = nodes[i].size();
      auto hs = st;
      for (int h = 0; h < 8; ++h) {
        add_angle(hs, h * pi / 4.);
      }
      add_angle(hs, hint);add_angle(hs, hint + .42);add_angle(hs, hint - .42);
      add_angle(hs, r.start.heading[0]);add_angle(hs, r.goal.heading[0]);
      for (double h:hs.angles) {
        Pose2d at{pos.x, pos.y, h};if (!map.clear(at)) {continue;}
        int base = int(records.size());records.resize(base + 3);nodes[i].push_back(
          {at, {base,
              base + 1,
              base + 2}});
        if (i == 0 && std::abs(delta(h, r.start.heading[0])) < 1e-7) {records[base].cost = 0.;}
      }
      if (first != nodes[i].size()) {groups[i].push_back({pos, first, nodes[i].size()});}
    }
  }
  auto improve = [&](int target, int source, double cost, Leg edge) {
      if (cost + 1e-7 < records[target].cost) {records[target] = {cost, source, std::move(edge)};}
    };
  auto best_source = [&](const Node & n, Mode desired) {
      int chosen = -1;double cost = inf;
      for (int m = 0; m < 3; ++m) {
        int id = n.states[m];
        const double estimate = records[id].cost + (m == int(desired) ? 0. : 21.);
        if (estimate < cost) {cost = estimate;chosen = id;}
      }
      return std::pair{chosen, cost};
    };
  for (std::size_t i = 0; i < points.size() && !run.stop(); ++i) {
    for (const auto & group:groups[i]) {
      for (auto na = group.first; na < group.last; ++na) {
        for (auto nb = group.first; nb < group.last; ++nb) {
          const auto & a = nodes[i][na];const auto & b = nodes[i][nb];
          double turn = delta(a.pose.yaw, b.pose.yaw);
          if (std::abs(turn) < 1e-6) {continue;}
          int src = records[a.states[0]].cost <
            records[a.states[1]].cost ? a.states[0] : a.states[1];
          const double cost = records[src].cost + 17. + 1.875 * std::abs(turn) /
            r.limits.spin_speed;
          if (cost >= records[b.states[2]].cost || !edge_clear(map, a.pose, {Mode::S, 0., turn})) {
            continue;
          }
          improve(b.states[2], src, cost, {Mode::S, a.pose, b.pose, {}});
        }
      }
    }
    for (std::size_t j = i + 1; j < points.size() && !run.stop(); ++j) {
      const double along = points[j].s - points[i].s;
      if (along > 6. * r.limits.radius && distance(points[i].p, points[j].p) < .965 * along) {
        continue;
      }
      for (const auto & a:nodes[i]) {
        const Point p{a.pose.x, a.pose.y};
        auto [ip, base] = best_source(a, Mode::A);
        auto [op, obase] = best_source(a, Mode::O);
        if (ip < 0 && op < 0) {continue;}
        for (const auto & group:groups[j]) {
          const Point q = group.p;
          const double length = distance(p, q);
          if (length < 1e-5 || length + 2.8 * r.limits.radius < .65 * along) {continue;}
          const double bearing = std::atan2(q.y - p.y, q.x - p.x);
          const double angle = std::abs(delta(a.pose.yaw, bearing));
          const double max_angle = 1.15 * length / r.limits.radius;
          const bool drive = ip >= 0 && angle < std::min(1.53, max_angle);
          const bool oblique = op >= 0 && angle > 1e-5 && angle < pi - 1e-4 &&
            (r.allow_reverse || angle <= pi / 2. + 1e-7);
          if (!drive && !oblique) {continue;}
          const double lateral_cost = obase + 11. * length + 3.2 +
            55. * std::max(0., -length * std::cos(angle));
          for (std::size_t k = group.first; k < group.last; ++k) {
            const auto & b = nodes[j][k];
            const double turn = std::abs(delta(a.pose.yaw, b.pose.yaw));
            if (drive && base + 1.5 * length + .65 < records[b.states[0]].cost &&
              turn * r.limits.radius < 1.4 * length &&
              std::abs(delta(b.pose.yaw, bearing)) < std::min(1.75, max_angle))
            {
              const double actual = arc_length(
                map, forward_arc(
                  a.pose,
                  b.pose), a.pose, b.pose,
                r.limits.radius);
              if (actual > 0.) {
                improve(
                  b.states[0], ip, base + 1.5 * actual + .65 + .3 * turn, {Mode::A, a.pose,
                    b.pose, {}});
              }
            }
            if (oblique && turn <= 1e-7 && lateral_cost < records[b.states[1]].cost &&
              map.clear(
                {(q.x + p.x) / 2., (q.y + p.y) / 2., a.pose.yaw},
                {(q.x - p.x) / 2., (q.y - p.y) / 2.}))
            {
              improve(b.states[1], op, lateral_cost, {Mode::O, a.pose, b.pose, {p, q}});
            }
          }
        }
      }
    }
  }
  std::vector<std::pair<double, int>> arrivals;
  for (const auto & n:nodes.back()) {
    if ((r.goal.constrain_heading[0] || r.goal.constrain_reference_yaw) &&
      std::abs(delta(n.pose.yaw, r.goal.heading[0])) > 1e-7) {continue;}
    for (auto k:n.states) {
      if (std::isfinite(records[k].cost)) {
        arrivals.emplace_back(records[k].cost, k);
      }
    }
  }
  std::sort(arrivals.begin(), arrivals.end());
  if (arrivals.empty() || run.stop()) {return std::nullopt;}
  SeedGeometry geometry(r);
  std::optional<Plan> best;
  for (const auto & arrival:arrivals) {
    auto k = arrival.second;
    if (run.stop()) {break;}
    std::vector<Leg> legs;
    for (; records[k].parent >= 0; k = records[k].parent) {
      auto edge = records[k].leg;
      if (edge.mode == Mode::A) {
        arc_length(
          map, forward_arc(
            edge.start,
            edge.end), edge.start, edge.end, r.limits.radius, &edge.path);
      }
      legs.push_back(std::move(edge));
    }
    std::reverse(legs.begin(), legs.end());
    if (auto plan = fit_passage(r, legs, {run.end, run.cancel, &geometry}, map)) {
      if (!best || prefer_single_passage(*plan, *best)) {best = std::move(plan);}
    }
  }
  return best;
}

std::optional<Plan> single_channel_motion(const Request & r, const Plan & guide, const Run & run)
{
  return solve_passage_stations(r, passage_stations(r, guide), run);
}
std::optional<Plan> single_channel_motion(const Request & r, const Route & route, const Run & run)
{
  if (route.size() < 2) {return std::nullopt;}
  Stations points{{route.front(), {r.start.heading[0]}, 0.}};
  double along = 0.;
  const double step = std::max(.20, .34 * r.limits.radius);
  for (std::size_t i = 1; i < route.size(); ++i) {
    along += distance(route[i - 1], route[i]);
    if (along < step && i + 1 < route.size()) {continue;}
    if (i + 1 == route.size() && along < .4 * step && points.size() > 1) {
      along += points.back().s - points[points.size() - 2].s;points.pop_back();
    }
    const auto a = points.back().p;
    const double yaw = std::atan2(route[i].y - a.y, route[i].x - a.x);
    add_angle(points.back(), yaw);
    points.push_back({route[i], {yaw}, points.back().s + along});along = 0.;
  }
  return solve_passage_stations(r, std::move(points), run);
}
} // namespace fwis_hybrid_joint::search_detail

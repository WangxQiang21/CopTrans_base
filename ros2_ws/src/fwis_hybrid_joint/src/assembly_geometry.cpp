#include "fwis_hybrid_joint/assembly_geometry.hpp"
#include "search_internal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <tuple>

namespace fwis_hybrid_joint {
namespace {
using search_detail::Point;
using search_detail::Route;
using search_detail::Run;
using search_detail::distance;
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double pi = search_detail::pi;

bool finite(Pose2d pose)
{
  return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.yaw);
}

bool valid_shape(const std::array<double, 2>& shape)
{
  return std::all_of(shape.begin(), shape.end(), [](double size) {
    return size > 0. && std::isfinite(size);
  });
}

// Python's original fully padded Euclidean distance transform can be
// sampled without evaluating the unsampled columns of its second pass.
struct ClearanceField {
  int stride{}, width{}, height{};
  double resolution{}, spacing{};
  Point origin;
  std::vector<double> clearance;

  int cell(int x, int y) const {return y * width + x;}
  int x(int id) const {return id % width;}
  int y(int id) const {return id / width;}
  bool inside(int x, int y) const {return x >= 0 && y >= 0 && x < width && y < height;}
  Point center(int id) const
  {
    return {origin.x + (stride * x(id) + .5) * resolution,
      origin.y + (stride * y(id) + .5) * resolution};
  }
  std::pair<double, double> coordinates(Point point) const
  {
    return {(point.x - origin.x - .5 * resolution) / spacing,
      (point.y - origin.y - .5 * resolution) / spacing};
  }
  template<typename Visitor>
  void neighbors(int id, double radius, Visitor&& visitor) const
  {
    constexpr std::array<std::array<int, 2>, 8> steps{{
      {1, 0}, {0, 1}, {-1, 0}, {0, -1}, {1, 1}, {-1, 1}, {-1, -1}, {1, -1}}};
    const int col = x(id), row = y(id);
    for (const auto& [dx, dy] : steps) {
      const int nx = col + dx, ny = row + dy;
      if (!inside(nx, ny) || clearance[cell(nx, ny)] < radius) continue;
      const bool diagonal = dx != 0 && dy != 0;
      if (diagonal && (clearance[cell(col, ny)] < radius || clearance[cell(nx, row)] < radius))
        continue;
      visitor(cell(nx, ny), diagonal ? std::sqrt(2.) : 1.);
    }
  }
};

double nearest_even(double value)
{
  const double down = std::floor(value);
  const double fraction = value - down;
  return fraction < .5 || (fraction == .5 && std::fmod(down, 2.) == 0.) ? down : down + 1.;
}

std::optional<ClearanceField> clearance_field(
  const GridSnapshot& grid, double coarse_spacing, const Run& run)
{
  if (grid.width() > 8192 || grid.height() > 8192 || run.stop()) return std::nullopt;
  const int fine_w = static_cast<int>(grid.width()), fine_h = static_cast<int>(grid.height());
  const int stride = static_cast<int>(std::clamp(
    nearest_even(coarse_spacing / grid.resolution()), 1., double(std::max(fine_w, fine_h))));
  const int width = (fine_w - 1) / stride + 1, height = (fine_h - 1) / stride + 1;
  ClearanceField result{stride, width, height, grid.resolution(), stride * grid.resolution(),
    grid.origin(), std::vector<double>(std::size_t(width) * height)};
  // Rows zero and fine_h+1 are the occupied padding. In each real row
  // the horizontal pass includes the one-cell left/right padding.
  std::vector<int> horizontal(std::size_t(width) * (fine_h + 2), 0);
  for (int y = 0; y < fine_h; ++y) {
    if (run.stop()) return std::nullopt;
    auto row = horizontal.begin() + std::size_t(y + 1) * width;
    int nearest = -1;
    for (int x = 0; x < fine_w; ++x) {
      if (grid.occupied(x, y)) nearest = x;
      if (x % stride == 0) row[x / stride] = x - nearest;
    }
    nearest = fine_w;
    for (int x = fine_w - 1; x >= 0; --x) {
      if (grid.occupied(x, y)) nearest = x;
      if (x % stride == 0) row[x / stride] = std::min(row[x / stride], nearest - x);
    }
  }
  // The lower envelope of parabolas f(y)+(y-q)^2 gives exact squared
  // Euclidean distance. Keep sites and their breakpoints in increasing order.
  std::vector<int> sites(fine_h + 2);
  std::vector<double> breaks(fine_h + 3);
  for (int x = 0; x < width; ++x) {
    if (run.stop()) return std::nullopt;
    auto value = [&](int row) {
        const double d = horizontal[std::size_t(row) * width + x];
        return d * d;
      };
    int last = 0;
    sites[0] = 0;
    breaks[0] = -infinity;
    breaks[1] = infinity;
    for (int row = 1; row <= fine_h + 1; ++row) {
      double at;
      do {
        const int prior = sites[last];
        at = (value(row) + double(row) * row - value(prior) - double(prior) * prior) /
          (2. * (row - prior));
        if (at > breaks[last]) break;
        --last;
      } while (true);
      sites[++last] = row;
      breaks[last] = at;
      breaks[last + 1] = infinity;
    }
    int active = 0;
    for (int y = 0; y < height; ++y) {
      const int row = y * stride + 1;
      while (breaks[active + 1] < row) ++active;
      const double delta = row - sites[active];
      result.clearance[result.cell(x, y)] =
        std::sqrt(value(sites[active]) + delta * delta) * result.resolution;
    }
  }
  return result;
}

template<typename Visitor>
void near_coarse_cells(const ClearanceField& field, Point at, int reach, Visitor&& visitor)
{
  const auto [sx, sy] = field.coordinates(at);
  const double nx = nearest_even(sx), ny = nearest_even(sy);
  if (!std::isfinite(nx) || !std::isfinite(ny) ||
    nx < -reach || ny < -reach || nx >= field.width + reach || ny >= field.height + reach)
    return;
  const int ix = static_cast<int>(nx), iy = static_cast<int>(ny);
  for (int y = std::max(0, iy - reach); y <= std::min(field.height - 1, iy + reach); ++y) {
    for (int x = std::max(0, ix - reach); x <= std::min(field.width - 1, ix + reach); ++x) {
      visitor(field.cell(x, y), std::hypot(x - sx, y - sy) * field.spacing);
    }
  }
}

std::pair<double, int> distance_anchor(const ClearanceField& field, Pose2d pose, double minimum)
{
  std::pair<double, int> best{infinity, -1};
  near_coarse_cells(field, {pose.x, pose.y}, 1, [&](int id, double penalty) {
    if (field.clearance[id] >= minimum) best = std::min(best, std::make_pair(penalty, id));
  });
  return best;
}

struct CellBounds {int x0, y0, x1, y1;};

CellBounds cells_in_box(const GridSnapshot& grid, Point local, double hx, double hy)
{
  const double res = grid.resolution();
  const auto index = [res](double edge, int count, bool upper) {
      const double guard = upper ? 1e-9 : -1e-9;
      return static_cast<int>(std::clamp(std::floor(edge / res + guard) + int(upper), 0., double(count)));
    };
  return {index(local.x - hx, grid.width(), false), index(local.y - hy, grid.height(), false),
    index(local.x + hx, grid.width(), true), index(local.y + hy, grid.height(), true)};
}

class Guide {
public:
  Guide(const GridSnapshot& grid, std::array<double, 2> shape, const Run& run)
  : grid_(grid), origin_(grid.origin()), radius_(std::hypot(shape[0], shape[1]) / 2.),
    collision_(grid, {{0., 0., shape[0], shape[1]}}), run_(run)
  {
  }

  std::vector<Point> anchors(Pose2d pose, bool allow_reverse) const
  {
    const Point endpoint{pose.x, pose.y};
    std::vector<Point> result;
    if (spin_clear(endpoint)) result.push_back(endpoint);
    for (double distance : {.40, .8, 1.2, 1.8, 2.5, 3.2}) {
      for (int sign : {1, -1}) {
        if (result.size() >= 4 || run_.stop()) return result;
        if (!allow_reverse && sign < 0) continue;
        const Point at{pose.x + sign * distance * std::cos(pose.yaw),
          pose.y + sign * distance * std::sin(pose.yaw)};
        if (spin_clear(at) && segment_clear(endpoint, at)) result.push_back(at);
      }
    }
    return result;
  }

  bool segment_clear(Point a, Point b) const
  {
    const Point half{.5 * (b.x - a.x), .5 * (b.y - a.y)};
    if (std::hypot(half.x, half.y) < 5e-9) return true;
    const double yaw = std::atan2(half.y, half.x);
    const Pose2d center{a.x + half.x, a.y + half.y, yaw};
    return collision_.check_translation(center, &yaw, 1, half, 0.).reason ==
      fwis_planning_core::CollisionReason::clear;
  }

  std::optional<ClearanceField> field() const {return clearance_field(grid_, .10, run_);}

  std::optional<Route> grid_route(const ClearanceField& field, Point a, Point b, double radius) const
  {
    const int source = nearest(field, a, radius), target = nearest(field, b, radius);
    if (source < 0 || target < 0) return std::nullopt;
    auto heuristic = [&](int id) {
        return std::hypot(field.x(id) - field.x(target), field.y(id) - field.y(target));
      };
    using Node = std::tuple<double, double, int, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> frontier;
    std::vector<double> distance(field.clearance.size(), infinity);
    std::vector<int> parent(field.clearance.size(), -1);
    frontier.emplace(0., 0., field.x(source), field.y(source));
    distance[source] = 0.;
    while (!frontier.empty() && !run_.stop()) {
      const auto [f, cost, x, y] = frontier.top();
      frontier.pop();
      (void)f;
      const int node = field.cell(x, y);
      if (cost != distance[node]) continue;
      if (node == target) {
        Route route{b};
        for (int at = node; at >= 0; at = parent[at]) route.push_back(field.center(at));
        route.push_back(a);
        std::reverse(route.begin(), route.end());
        return shortcut(route);
      }
      field.neighbors(node, radius, [&](int next, double step) {
        const double gap = field.clearance[next];
        const double next_cost = cost + step * (1. + .035 / (gap * gap));
        if (next_cost >= distance[next]) return;
        distance[next] = next_cost;
        parent[next] = node;
        frontier.emplace(next_cost + heuristic(next), next_cost, field.x(next), field.y(next));
      });
    }
    return std::nullopt;
  }

  double radius() const {return radius_;}

private:
  bool spin_clear(Point point) const
  {
    const Point local{point.x - origin_.x, point.y - origin_.y};
    const double res = grid_.resolution(), half = res / 2.;
    if (local.x - radius_ <= 0. || local.y - radius_ <= 0. ||
      local.x + radius_ >= grid_.width() * res || local.y + radius_ >= grid_.height() * res)
      return false;
    const auto [x0, y0, x1, y1] = cells_in_box(grid_, local, radius_, radius_);
    const double squared = radius_ * radius_;
    for (int y = y0; y < y1; ++y) {
      for (int x = x0; x < x1; ++x) {
        if (!grid_.occupied(x, y)) continue;
        const double dx = std::max(0., std::abs((x + .5) * res - local.x) - half);
        const double dy = std::max(0., std::abs((y + .5) * res - local.y) - half);
        if (dx * dx + dy * dy <= squared + 1e-12) return false;
      }
    }
    return true;
  }

  int nearest(const ClearanceField& field, Point at, double radius) const
  {
    std::tuple<double, int, int> best{infinity, -1, -1};
    near_coarse_cells(field, at, 3, [&](int id, double) {
      if (field.clearance[id] < radius) return;
      const auto center = field.center(id);
      if (spin_clear(center) && segment_clear(at, center))
        best = std::min(best, std::make_tuple(distance(center, at), field.x(id), field.y(id)));
    });
    const auto [gap, x, y] = best;
    return std::isfinite(gap) ? field.cell(x, y) : -1;
  }

  std::optional<Route> shortcut(const Route& path) const
  {
    std::vector<std::size_t> candidates;
    for (std::size_t i = 1; i < path.size(); ++i) {
      if (run_.stop()) return std::nullopt;
      if (spin_clear(path[i])) candidates.push_back(i);
    }
    Route simple{path.front()};
    std::size_t last = 0;
    while (last + 1 < path.size() && !run_.stop()) {
      auto next = std::find_if(candidates.rbegin(), candidates.rend(), [&](std::size_t i) {
        return i > last && segment_clear(simple.back(), path[i]);
      });
      if (next == candidates.rend()) return std::nullopt;
      last = *next;
      if (distance(simple.back(), path[last]) > 1e-7) simple.push_back(path[last]);
    }
    return last + 1 == path.size() ? std::optional<Route>(std::move(simple)) : std::nullopt;
  }

  const GridSnapshot& grid_;
  Point origin_;
  double radius_;
  fwis_planning_core::CollisionKernel collision_;
  const Run& run_;
};

double motion_duration(double amount, double speed, double acceleration, double jerk,
                       double dwell, double ramp = 0.)
{
  const double peak = ramp > 0. ? 1. / (1. - ramp) : 1.875;
  const double second = ramp > 0. ? 1.5 * peak / ramp : 10. / std::sqrt(3.);
  const double third = ramp > 0. ? 6. * peak / (ramp * ramp) : 60.;
  return 1.025 * std::max({dwell, peak * amount / speed,
    std::sqrt(second * amount / acceleration), std::cbrt(third * amount / jerk)});
}

Plan guided_plan(const Request& request, Point departure, Point arrival, const Route& route)
{
  const auto& limits = request.limits;
  auto current = request.start.reference;
  current.yaw = request.start.heading[0];
  Plan plan;
  auto append = [&](Phase motion) {
      const auto before = plan.phases.size();
      search_detail::append_motion(request, plan, std::move(motion));
      if (plan.phases.size() == before + 2) plan.phases[before].duration += .01;
    };
  auto spin = [&](double yaw) {
      const double angle = search_detail::delta(current.yaw, yaw);
      if (std::abs(angle) < 1e-7) return;
      Sample rest;
      rest.reference = current;
      rest.bodies[0].pose = current;
      auto motion = search_detail::stationary_spin(request, rest, {yaw, 0., 0.});
      motion.duration = motion_duration(std::abs(angle), std::min(limits.spin_speed,
        2. * limits.wheel_speed / std::hypot(limits.wheelbase, limits.track)),
        limits.spin_acceleration, limits.spin_jerk, limits.min_motion_duration);
      append(std::move(motion));
      current.yaw += angle;
    };
  auto straight = [&](Point at, std::optional<double> prescribed = std::nullopt) {
      if (distance({current.x, current.y}, at) < 1e-7) return;
      const double direction = std::atan2(at.y - current.y, at.x - current.x);
      const double yaw = prescribed.value_or(!request.allow_reverse ||
        std::abs(search_detail::delta(current.yaw, direction)) < pi / 2. ? direction : direction + pi);
      spin(yaw);
      const int gear = std::cos(direction - current.yaw) > 0. ? 1 : -1;
      const Pose2d destination{at.x, at.y, current.yaw};
      const bool merge = !plan.phases.empty() && plan.phases.back().mode == Mode::A &&
        plan.phases.back().kind == Kind::Motion && plan.phases.back().gear[0] == gear;
      auto from = current;
      if (merge) {
        from.x = plan.phases.back().pieces.front().x.front();
        from.y = plan.phases.back().pieces.front().y.front();
      }
      auto motion = search_detail::straight_motion(request, from, destination, gear);
      const double length = distance({from.x, from.y}, at), speed = std::min(limits.speed, limits.wheel_speed);
      motion.duration = motion_duration(length, speed, limits.acceleration, limits.jerk, limits.min_motion_duration);
      constexpr double ramp = .125;
      const double cruise = motion_duration(
        length, speed, limits.acceleration, limits.jerk, limits.min_motion_duration, ramp);
      if (cruise < motion.duration) {
        motion.duration = cruise;
        motion.cruise_ramp_fraction = ramp;
      }
      if (merge) plan.phases.back() = std::move(motion);
      else append(std::move(motion));
      current = destination;
    };
  straight(departure, request.start.heading[0]);
  for (std::size_t i = 1; i < route.size(); ++i) straight(route[i]);
  const Point goal{request.goal.reference.x, request.goal.reference.y};
  const double yaw = request.goal.constrain_heading[0] ? request.goal.heading[0] : request.goal.reference.yaw;
  if (distance(goal, arrival) > 1e-7) straight(goal, yaw);
  else spin(yaw);
  return plan;
}
}  // namespace

std::optional<AssemblyDistanceMatrix> coarse_dock_distances(
  const GridSnapshot& grid, const std::array<Pose2d, 3>& starts, const std::array<Pose2d, 3>& docks,
  double half_width, Clock::time_point deadline, const Cancel& cancel)
{
  if (!std::isfinite(half_width) || half_width <= 0. ||
    !std::all_of(starts.begin(), starts.end(), finite) || !std::all_of(docks.begin(), docks.end(), finite))
    return std::nullopt;
  const Run run{deadline, cancel};
  const auto field = clearance_field(grid, .25, run);
  if (!field) return std::nullopt;
  std::array<std::pair<double, int>, 3> source{}, target{};
  for (int i = 0; i < 3; ++i) {
    source[i] = distance_anchor(*field, starts[i], half_width);
    target[i] = distance_anchor(*field, docks[i], half_width);
    if (source[i].second < 0 || target[i].second < 0) return std::nullopt;
  }
  AssemblyDistanceMatrix result;
  for (int column = 0; column < 3; ++column) {
    using Node = std::pair<double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> queue;
    std::vector<double> costs(field->clearance.size(), infinity);
    costs[target[column].second] = 0.;
    queue.emplace(0., target[column].second);
    std::size_t remaining = source.size();
    while (!queue.empty() && remaining) {
      if (run.stop()) return std::nullopt;
      const auto [cost, at] = queue.top();
      queue.pop();
      if (cost != costs[at]) continue;
      for (const auto& [penalty, id] : source) {
        (void)penalty;
        if (id == at) --remaining;
      }
      if (!remaining) break;
      field->neighbors(at, half_width, [&](int next, double distance) {
        const double candidate = cost + distance * field->spacing;
        if (candidate < costs[next]) {
          costs[next] = candidate;
          queue.emplace(candidate, next);
        }
      });
    }
    for (int row = 0; row < 3; ++row)
      result[row][column] = source[row].first + costs[source[row].second] + target[column].first;
  }
  return result;
}

std::shared_ptr<const GridSnapshot> parking_reservation_grid(
  const std::shared_ptr<const GridSnapshot>& grid, const std::vector<Pose2d>& reservations,
  std::array<double, 2> shape, Clock::time_point deadline, const Cancel& cancel)
{
  const Run run{deadline, cancel};
  if (!grid || !valid_shape(shape) || run.stop() || grid->width() > 8192 || grid->height() > 8192 ||
    !std::all_of(reservations.begin(), reservations.end(), finite)) return {};
  if (reservations.empty()) return grid;
  std::vector<std::uint8_t> occupied(grid->width() * grid->height());
  for (std::size_t y = 0; y < grid->height(); ++y) {
    if (run.stop()) return {};
    for (std::size_t x = 0; x < grid->width(); ++x)
      occupied[y * grid->width() + x] = grid->occupied(x, y) ? 100 : 0;
  }
  const auto origin = grid->origin();
  const double res = grid->resolution(), half = .5 * res;
  const double length = .5 * shape[0], width = .5 * shape[1];
  for (auto pose : reservations) {
    if (run.stop()) return {};
    const Point local{pose.x - origin.x, pose.y - origin.y};
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const double hx = std::abs(c) * length + std::abs(s) * width;
    const double hy = std::abs(s) * length + std::abs(c) * width;
    const double support = half * (std::abs(c) + std::abs(s)) + 1e-10;
    const auto [x0, y0, x1, y1] = cells_in_box(*grid, local, hx, hy);
    for (int y = y0; y < y1; ++y) {
      for (int x = x0; x < x1; ++x) {
        const double dx = (x + .5) * res - local.x, dy = (y + .5) * res - local.y;
        if (std::abs(dx) <= hx + half + 1e-10 && std::abs(dy) <= hy + half + 1e-10 &&
          std::abs(c * dx + s * dy) <= length + support &&
          std::abs(-s * dx + c * dy) <= width + support)
          occupied[std::size_t(y) * grid->width() + x] = 100;
      }
    }
  }
  return std::make_shared<GridSnapshot>(
    grid->width(), grid->height(), res, origin, std::move(occupied));
}

AssemblyGuideResult guide_assembly_approach(
  const Request& request, Clock::time_point deadline, const Cancel& cancel,
  std::optional<std::array<double, 2>> shape)
{
  const Run run{deadline, cancel};
  AssemblyGuideResult result;
  if (!request.grid || request.vehicles.size() != 1 || request.cargo ||
    !finite(request.start.reference) || !finite(request.goal.reference) ||
    !std::isfinite(request.start.heading[0]) || !std::isfinite(request.goal.heading[0]) ||
    request.grid->width() > 8192 || request.grid->height() > 8192 || run.stop())
    return result;
  const auto footprint = shape.value_or(std::array<double, 2>{request.vehicles[0][2], request.vehicles[0][3]});
  if (!valid_shape(footprint)) return result;
  try {
    Guide guide(*request.grid, footprint, run);
    auto start = request.start.reference, goal = request.goal.reference;
    start.yaw = request.start.heading[0];
    if (request.goal.constrain_heading[0]) goal.yaw = request.goal.heading[0];
    const auto starts = guide.anchors(start, request.allow_reverse);
    // Arrival is the reverse traversal from the desired terminal pose.
    if (!request.allow_reverse) goal.yaw += pi;
    const auto goals = guide.anchors(goal, request.allow_reverse);
    auto attempt = [&](Point a, Point b, const Route& route) {
        auto plan = guided_plan(request, a, b, route);
        result.audits.push_back(certify(request, plan, deadline, cancel));
        if (result.audits.back().executable) result.plan = std::move(plan);
        return result.plan.has_value() || result.audits.size() == 8 || run.stop();
      };
    for (auto a : starts) for (auto b : goals) {
      if (run.stop() || (guide.segment_clear(a, b) && attempt(a, b, {a, b}))) return result;
    }
    if (starts.empty() || goals.empty()) return result;
    const auto field = guide.field();
    if (!field) return result;
    const double radius = guide.radius();
    for (double threshold : {radius + .5 * field->resolution, .88 * radius, .73 * radius}) {
      for (auto a : starts) for (auto b : goals) {
        if (run.stop()) return result;
        const auto route = guide.grid_route(*field, a, b, threshold);
        if (route && attempt(a, b, *route)) return result;
      }
    }
  } catch (const std::exception& e) {
    result.audits.push_back({false, e.what()});
  }
  return result;
}
}  // namespace fwis_hybrid_joint

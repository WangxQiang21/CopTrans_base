#include "fwis_hybrid_joint/assembly_geometry.hpp"
#include "search_internal.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_map>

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

struct DockAnchor {
  Point position;
  double yaw;
};

class Guide {
public:
  Guide(const GridSnapshot& grid, std::array<double, 2> shape, const Run& run)
  : grid_(grid), origin_(grid.origin()), radius_(std::hypot(shape[0], shape[1]) / 2.),
    collision_(grid, {{0., 0., shape[0], shape[1]}}), run_(run)
  {
  }

  std::vector<DockAnchor> anchors(Pose2d pose, bool allow_reverse) const
  {
    const Point endpoint{pose.x, pose.y};
    std::vector<DockAnchor> result;
    const bool can_spin = spin_clear(endpoint);
    if (can_spin) result.push_back({endpoint, pose.yaw});
    for (double distance : {.40, .8, 1.2, 1.8, 2.5, 3.2}) {
      for (int sign : {1, -1}) {
        if (result.size() >= 4 || run_.stop()) return result;
        if (!allow_reverse && sign < 0) continue;
        const Point at{pose.x + sign * distance * std::cos(pose.yaw),
          pose.y + sign * distance * std::sin(pose.yaw)};
        if (spin_clear(at) && segment_clear(endpoint, at)) result.push_back({at, pose.yaw});
      }
    }
    if (result.size() > static_cast<std::size_t>(can_spin)) return result;
    // Reach spin-clear space through a side opening. A spin-clear bay allows
    // rotating before this connection. Otherwise retain chassis heading.
    for (double distance : {.40, .8, 1.2, 1.8, 2.5, 3.2}) {
      for (int sign : {1, -1}) {
        if (result.size() >= 4 || run_.stop()) return result;
        const Point at{pose.x - sign * distance * std::sin(pose.yaw),
                       pose.y + sign * distance * std::cos(pose.yaw)};
        const double yaw = can_spin ? pose.yaw + sign * pi / 2. : pose.yaw;
        if (spin_clear(at) && segment_clear(endpoint, at, yaw)) result.push_back({at, yaw});
      }
    }
    return result;
  }

  bool segment_clear(Point a, Point b, std::optional<double> heading = std::nullopt) const
  {
    const Point half{.5 * (b.x - a.x), .5 * (b.y - a.y)};
    if (std::hypot(half.x, half.y) < 5e-9) return true;
    const double yaw = heading.value_or(std::atan2(half.y, half.x));
    const Pose2d center{a.x + half.x, a.y + half.y, yaw};
    return collision_.check_translation(center, &yaw, 1, half, 0.).reason ==
      fwis_planning_core::CollisionReason::clear;
  }

  std::optional<ClearanceField> field(double spacing=.10) const {return clearance_field(grid_, spacing, run_);}

  std::optional<Route> grid_route(const ClearanceField& field, Point a, Point b, double radius, bool centerline=false) const
  {
    const auto near=[&](Point p){return centerline?distance_anchor(field,{p.x,p.y,0.},radius).second:nearest(field,p,radius);};
    const int source=near(a),target=near(b);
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
        return centerline?std::optional<Route>(std::move(route)):shortcut(route);
      }
      field.neighbors(node, radius, [&](int next, double step) {
        const double gap = field.clearance[next];
        const double next_cost = cost + step * (1. + (centerline ? .65 : .035) / (gap * gap));
        if (next_cost >= distance[next]) return;
        distance[next] = next_cost;
        parent[next] = node;
        frontier.emplace(next_cost + heuristic(next), next_cost, field.x(next), field.y(next));
      });
    }
    return std::nullopt;
  }

  double radius() const {return radius_;}
  const fwis_planning_core::CollisionKernel& collision() const {return collision_;}

  std::vector<double> remaining_distance(const ClearanceField& field,Pose2d goal,double minimum) const
  {
    std::vector<double> cost(field.clearance.size(),infinity);
    auto [gap,target]=distance_anchor(field,goal,minimum);
    if(target<0)return cost;
    using Node=std::pair<double,int>;
    std::priority_queue<Node,std::vector<Node>,std::greater<Node>> queue;
    queue.emplace(gap,target);
    cost[target]=gap;
    while(!queue.empty() && !run_.stop()){
      const auto [distance,node]=queue.top();queue.pop();
      if(distance!=cost[node])continue;
      field.neighbors(node,minimum,[&](int next,double length){
        const double next_cost=distance+length*field.spacing;
        if(next_cost>=cost[next])return;
        cost[next]=next_cost;
        queue.emplace(next_cost,next);
      });
    }
    return cost;
  }

  bool rotation_clear(Point p,double from,double to) const
  {
    if(spin_clear(p))return true;
    const auto turn=search_detail::delta(from,to);
    const int steps=std::max(1,int(std::ceil(radius_*std::abs(turn)/.018)));
    const double padding=radius_*std::abs(turn)/(2.*steps);
    for(int i=0;i<steps;++i){
      const double yaw=from+turn*(i+.5)/steps;
      if(collision_.check({p.x,p.y,yaw},&yaw,1,padding).reason!=fwis_planning_core::CollisionReason::clear)
        return false;
    }
    return true;
  }

  // Narrow parking aisles can admit a fixed-heading translation without room for a spin.
  // The lattice uses a lower bound on travel and a conservative disk only as a fast path.
  std::vector<DockAnchor> oriented_route(const ClearanceField& field, Pose2d start, Pose2d goal,
      double half_width,bool allow_reverse,double spin_stop_cost=.5) const
  {
    std::vector<double> angles{start.yaw};
    const auto angle_index=[&](double yaw){
      for(std::size_t i=0;i<angles.size();++i)
        if(std::abs(search_detail::delta(angles[i],yaw))<1e-7)return int(i);
      angles.push_back(yaw);
      return int(angles.size()-1);
    };
    int final_angle=angle_index(goal.yaw);
    const bool prefer_fewer_stops=spin_stop_cost>.5;
    const double angular_spacing=2.*field.spacing;
    const double desired_bins=2.*pi*radius_/angular_spacing;
    const int angular_bins=std::clamp(prefer_fewer_stops ? 8*int(std::ceil(desired_bins/8.)) :
                                      int(std::ceil(desired_bins)),16,120);
    const double angular_step=2.*pi/angular_bins;
    for(int i=0;i<angular_bins;++i)angle_index(i*angular_step);
    int initial_angle=0;
    if(prefer_fewer_stops){
      for(auto& yaw:angles)yaw=std::remainder(yaw,2*pi);
      std::sort(angles.begin(),angles.end());
      const auto lookup=[&](double yaw){
        return int(std::find_if(angles.begin(),angles.end(),[&](double entry){
          return std::abs(search_detail::delta(entry,yaw))<1e-7;
        })-angles.begin());
      };
      initial_angle=lookup(start.yaw);
      final_angle=lookup(goal.yaw);
    }
    const int cells=field.width*field.height;
    const Point from{start.x,start.y},to{goal.x,goal.y};
    const auto gap_guard=std::sqrt(2.)*field.resolution;
    const auto minimum=std::max(0.,half_width-gap_guard);
    const auto distance_to_goal=prefer_fewer_stops?remaining_distance(field,goal,minimum):std::vector<double>{};
    const auto allowed=[&](Point a,Point b,double yaw){
      return allow_reverse || (b.x-a.x)*std::cos(yaw)+(b.y-a.y)*std::sin(yaw)>=-1e-8;
    };
    const auto movement_cost=[&](Point a,Point b,double yaw){
      const double length=distance(a,b);
      if(!prefer_fewer_stops || length<1e-8)return length;
      const double turn=std::abs(search_detail::delta(yaw,std::atan2(b.y-a.y,b.x-a.x)));
      if(turn<1e-6)return length;
      return length*(turn>pi*.72?8.:4.5);
    };
    std::vector<double> costs(cells*angles.size(),infinity);
    std::vector<int> parent(costs.size(),-2);
    std::vector<signed char> terminals(cells,0),spin(cells,-1);
    std::vector<signed char> angular_sweeps(prefer_fewer_stops?costs.size():0,-1);
    using Label=std::tuple<double,double,int>;
    std::priority_queue<Label,std::vector<Label>,std::greater<Label>> open;
    const auto offer=[&](int key,int before,double cost){
      if(cost>=costs[key]-1e-9)return;
      costs[key]=cost;parent[key]=before;
      const double remaining=distance_to_goal.empty()?infinity:distance_to_goal[key%cells];
      open.emplace(cost+(prefer_fewer_stops?3.5:1.)*(std::isfinite(remaining)?remaining:distance(field.center(key%cells),to)),cost,key);
    };
    const int reach=std::max(2,int(std::ceil(2.*radius_/field.spacing)));
    near_coarse_cells(field,from,reach,[&](int cell,double){
      const Point p=field.center(cell);
      if(allowed(from,p,start.yaw) && segment_clear(from,p,start.yaw))
        offer(initial_angle*cells+cell,-1,movement_cost(from,p,start.yaw));
    });
    near_coarse_cells(field,to,reach,[&](int cell,double){
      const Point p=field.center(cell);
      if(allowed(p,to,goal.yaw) && segment_clear(p,to,goal.yaw))terminals[cell]=1;
    });
    while(!open.empty() && !run_.stop()){
      const auto [estimate,cost,key]=open.top();open.pop();
      if(cost!=costs[key])continue;
      const int cell=key%cells,h=key/cells;
      if(terminals[cell] && h==final_angle){
        std::vector<DockAnchor> raw{{to,goal.yaw}};
        for(int k=key;k>=0;k=parent[k])raw.push_back({field.center(k%cells),angles[k/cells]});
        raw.push_back({from,start.yaw});
        std::reverse(raw.begin(),raw.end());
        std::vector<DockAnchor> route{raw.front()};
        for(std::size_t i=0;i+1<raw.size();){
          std::size_t last=i+1;
          while(last+1<raw.size() && raw[last+1].yaw==raw[i].yaw && raw[last].yaw==raw[i].yaw)++last;
          if(prefer_fewer_stops){
            const auto forward=[&](std::size_t j){
              const auto a=raw[j],b=raw[j+1];const auto d=distance(a.position,b.position);
              return d>1e-8 && movement_cost(a.position,b.position,a.yaw)<1.1*d;
            };
            const bool initial=forward(i);
            std::size_t j=i+1;while(j<last && forward(j)==initial)++j;last=j;
          }
          while(last>i+1 && !segment_clear(raw[i].position,raw[last].position,raw[i].yaw))--last;
          route.push_back(raw[last]);i=last;
        }
        return route;
      }
      const auto p=field.center(cell);
      field.neighbors(cell,minimum,[&](int next,double step){
        const auto q=field.center(next);
        const double length=step*field.spacing;
        if(cost+length>=costs[h*cells+next] || !allowed(p,q,angles[h]))return;
        if(field.clearance[cell]>radius_+gap_guard+length || segment_clear(p,q,angles[h]))
          offer(h*cells+next,key,cost+movement_cost(p,q,angles[h]));
      });
      if(spin[cell]<0)spin[cell]=field.clearance[cell]>radius_+gap_guard || spin_clear(p);
      if(prefer_fewer_stops && !spin[cell]){
        const int bins=static_cast<int>(angles.size());
        for(int direction:{1,-1}){
          int previous=h;
          double rotation=0.;
          for(int count=1;count<bins && !run_.stop();++count){
            const int target=(previous+direction+bins)%bins;
            const double turn=std::abs(search_detail::delta(angles[previous],angles[target]));
            rotation+=turn;
            if(rotation>pi+1e-9)break;
            auto& clear=angular_sweeps[(direction>0?previous:target)*cells+cell];
            if(clear<0)clear=rotation_clear(p,angles[previous],angles[target]);
            if(!clear)break;
            offer(target*cells+cell,key,cost+spin_stop_cost+rotation);
            previous=target;
          }
        }
        continue;
      }
      for(std::size_t target=0;target<angles.size();++target){
        const double turn=search_detail::delta(angles[h],angles[target]);
        const int next=int(target)*cells+cell;
        const double new_cost=cost+spin_stop_cost+std::abs(turn);
        if(int(target)==h || new_cost>=costs[next])continue;
        if(!spin[cell]){
          if(std::abs(turn)>angular_step+1e-7)continue;
          const int steps=std::max(1,int(std::ceil(radius_*std::abs(turn)/field.resolution)));
          const double padding=radius_*std::abs(turn)/(2.*steps);
          bool clear=true;
          for(int sample=0;sample<steps && clear;++sample){
            const double yaw=angles[h]+turn*(sample+.5)/steps;
            clear=collision_.check({p.x,p.y,yaw},&yaw,1,padding).reason==fwis_planning_core::CollisionReason::clear;
          }
          if(!clear)continue;
        }
        offer(next,key,new_cost);
      }
    }
    return {};
  }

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

Plan guided_plan(const Request& request, DockAnchor departure, DockAnchor arrival, const Route& route,
                 const std::vector<DockAnchor>& oriented = {})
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
      const double longitudinal = std::cos(direction - current.yaw);
      const bool lateral = prescribed && std::abs(std::sin(direction-current.yaw)) > 1e-7;
      const int gear = longitudinal >= -1e-7 ? 1 : -1;
      const Pose2d destination{at.x, at.y, current.yaw};
      const bool merge = !lateral && !plan.phases.empty() && plan.phases.back().mode == Mode::A &&
        plan.phases.back().kind == Kind::Motion && plan.phases.back().gear[0] == gear;
      auto from = current;
      if (merge) {
        from.x = plan.phases.back().pieces.front().x.front();
        from.y = plan.phases.back().pieces.front().y.front();
      }
      auto motion = search_detail::straight_motion(request, from, destination, gear);
      const double length = distance({from.x, from.y}, at);
      double speed = std::min(limits.speed, limits.wheel_speed);
      if (lateral) {
        motion.mode = Mode::O;
        motion.heading0[0] = motion.heading1[0] = current.yaw;
        if (limits.high_steer_speed > 0. && limits.high_steer_angle < pi / 2.)
          speed = std::min(speed, limits.high_steer_speed);
      }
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
  straight(departure.position, departure.yaw);
  for(const auto& step:oriented){
    spin(step.yaw);
    straight(step.position,step.yaw);
  }
  for (std::size_t i = 1; i < route.size(); ++i) straight(route[i]);
  const Point goal{request.goal.reference.x, request.goal.reference.y};
  const double yaw = request.goal.constrain_heading[0] ? request.goal.heading[0] : request.goal.reference.yaw;
  if (distance(goal, arrival.position) > 1e-7)
    straight(goal, request.allow_reverse ? arrival.yaw : arrival.yaw - pi);
  if (request.goal.constrain_heading[0] || request.goal.constrain_reference_yaw) spin(yaw);
  return plan;
}

// The polygonal guide supplies a certified incumbent even when a smooth
// fit fails in a narrow bay. Smooth only its Ackermann/spin spans. A
// clearance-critical oblique release or insertion remains exactly in place.
std::optional<Plan> smooth_guide(const Request& request,const Plan& guide,
    const fwis_planning_core::CollisionKernel& map,const Run& run,bool align_at_dock = false)
{
  std::vector<const Phase*> motions;
  for (const auto& phase : guide.phases)
    if (phase.kind == Kind::Motion) motions.push_back(&phase);
  auto begin = motions.begin();
  const auto quiet_until = run.until(Clock::now() + std::chrono::milliseconds(450));
  while (begin != motions.end() && !quiet_until.stop()) {
    if ((*begin)->mode == Mode::O) {
      ++begin;
      continue;
    }
    const auto end = std::find_if(begin, motions.end(), [](const Phase* p) {return p->mode == Mode::O;});
    if ((align_at_dock && end != motions.end()) ||
        std::none_of(begin, end, [](const Phase* p) {return p->mode == Mode::S;})) {
      begin = end;
      continue;
    }
    const auto terminal = *std::prev(end);
    const auto finish = evaluate_phase(request, *terminal, terminal->duration);
    for (auto first = begin; first != end && !quiet_until.stop(); ++first) {
      const auto start = evaluate_phase(request, **first, 0.);
      Route route{{start.reference.x, start.reference.y}};
      for (auto motion = first; motion != end; ++motion) {
        const auto sample = evaluate_phase(request, **motion, (*motion)->duration);
        const Point point{sample.reference.x, sample.reference.y};
        if (distance(route.back(), point) > 1e-7) route.push_back(point);
      }
      if (route.size() < 2 || std::none_of(first, end, [](const Phase* p) {return p->mode == Mode::S;}))
        break;
      auto local = request;
      local.start = {start.reference, uniform_vehicle_slots(start.bodies.front().pose.yaw)};
      local.goal = {finish.reference, uniform_vehicle_slots(finish.bodies.front().pose.yaw)};
      const bool free_arrival = end == motions.end() && !request.goal.constrain_heading[0]
                                && !request.goal.constrain_reference_yaw;
      if (align_at_dock || free_arrival) {
        // A free arrival tangent can reach the mount without driving a loop
        // to match the final heading. Certify the spin at the actual mount.
        local.goal.constrain_heading.fill(false);
        local.goal.constrain_reference_yaw = false;
        local.allow_reverse = false;
      }
      auto fitted = search_detail::single_cruise(local, route, quiet_until, &map);
      if (!fitted) continue;
      Plan refined;
      const auto append = [&](const Phase& motion) {
          const auto before = refined.phases.size();
          search_detail::append_motion(request, refined, motion);
          if (refined.phases.size() == before + 2) refined.phases[before].duration += .01;
        };
      for (auto motion = motions.begin(); motion != first; ++motion) append(**motion);
      for (const auto& phase : fitted->phases)
        if (phase.kind == Kind::Motion) append(phase);
      if (align_at_dock && !free_arrival) {
        const auto& last = refined.phases.back();
        const auto arrival = evaluate_phase(request, last, last.duration);
        if (std::abs(search_detail::delta(arrival.bodies.front().pose.yaw, local.goal.heading.front())) > 1e-7)
          append(search_detail::stationary_spin(request, arrival, local.goal.heading));
      }
      for (auto motion = end; motion != motions.end(); ++motion) append(**motion);
      if (duration(refined) + 1e-6 < duration(guide) &&
          certify(request, refined, run.end, run.cancel).executable) return refined;
    }
    begin = end;
  }
  return std::nullopt;
}

struct PassageCost {
  double seconds{}, backward_m{};
  bool auxiliary{};
};

PassageCost passage_cost(const Plan& plan)
{
  PassageCost cost{duration(plan)};
  std::optional<Mode> last;
  int last_gear=0;
  for(const auto& phase:plan.phases){
    if(phase.kind!=Kind::Motion)continue;
    if(last && *last!=phase.mode)cost.seconds+=11.;
    // A same-gear handoff also interrupts cruise, though its mode label is unchanged.
    if(last==Mode::A && phase.mode==Mode::A && last_gear==phase.gear[0])cost.seconds+=3.;
    last_gear=phase.gear[0];
    const bool reverse_a=phase.mode==Mode::A && phase.gear[0]<0;
    cost.auxiliary|=phase.mode!=Mode::A || reverse_a;
    if(phase.mode==Mode::O || reverse_a){
      const double cs=std::cos(phase.heading0[0]),sn=std::sin(phase.heading0[0]);
      for(const auto& p:phase.pieces){
        for(std::size_t k=1;k<p.x.size();++k){
          const double dx=p.x[k]-p.x[k-1],dy=p.y[k]-p.y[k-1];
          const double ds=std::hypot(dx,dy);
          if(phase.mode==Mode::O)cost.seconds+=10.*ds;
          cost.backward_m+=reverse_a?ds:std::max(0.,-dx*cs-dy*sn);
        }
      }
    }
    last=phase.mode;
  }
  cost.seconds+=55.*cost.backward_m;
  return cost;
}

double single_execution_cost(const Plan& plan) {return passage_cost(plan).seconds;}

std::optional<Plan> forward_passage_guide(const Request& r,Clock::time_point deadline,const Cancel& cancel)
{
  const Run run{deadline,cancel};
  if(!r.grid || r.vehicles.size()!=1 || r.cargo || run.stop() || !(r.limits.radius>0.) ||
     !std::isfinite(r.limits.radius) || !valid_shape({r.vehicles[0][2],r.vehicles[0][3]}) ||
     r.vehicles[0][0]!=0. || r.vehicles[0][1]!=0.)return {};
  const auto& car=r.vehicles.front();
  const Guide guide(*r.grid,{car[2],car[3]},run);
  const auto field=guide.field(std::clamp(car[3]/8.,.05,.12));
  if(!field)return {};
  auto a=r.start.reference,b=r.goal.reference;
  a.yaw=r.start.heading[0];
  if(r.goal.constrain_heading[0])b.yaw=r.goal.heading[0];
  const double minimum=std::max(0.,.5*car[3]-.8*field->resolution);
  std::optional<Plan> best;
  const auto consider=[&](std::optional<Plan> plan){
    if(plan && (!best || prefer_single_passage(*plan,*best)))best=std::move(plan);
  };
  const auto initial=Clock::now();const auto remaining=deadline-initial;
  const auto refit_time=std::min(remaining/10,std::chrono::duration_cast<Clock::duration>(
      std::chrono::milliseconds(620)));
  if(auto route=guide.grid_route(*field,{a.x,a.y},{b.x,b.y},minimum,true)){
    consider(search_detail::single_channel_motion(r,*route,run.until(initial+remaining*3/8)));
  }
  if(best && single_execution_cost(*best)==duration(*best))return best;
  const auto goal_dist=guide.remaining_distance(*field,b,minimum),start_dist=guide.remaining_distance(*field,a,minimum);
  const auto estimate=[&](Pose2d p,bool backward){
    auto [x,y]=field->coordinates({p.x,p.y});
    int ix=int(std::round(x)),iy=int(std::round(y));const auto dest=backward?a:b;
    double d=std::hypot(p.x-dest.x,p.y-dest.y);
    if(!field->inside(ix,iy))return d;
    const auto& distances=backward?start_dist:goal_dist;
    const double h=distances[field->cell(ix,iy)];return std::isfinite(h)?std::max(h,d):d;
  };
  const auto tree_until=run.until(std::min(initial+remaining*5/8,Clock::now()+std::chrono::milliseconds(1420)));
  auto connected=search_detail::forward_trees(r,tree_until,estimate);
  if(connected){
    if(single_execution_cost(*connected)>duration(*connected)+32.){
      auto fit=run.until(Clock::now()+std::min((deadline-Clock::now())/3,
        std::chrono::duration_cast<Clock::duration>(std::chrono::milliseconds(1150))));
      consider(search_detail::single_channel_motion(r,*connected,fit));
    }
    consider(std::move(connected));
  }
  if(best && single_execution_cost(*best)<duration(*best)+.01)return best;
  for(double spacing:{field->spacing,std::clamp(car[3]/22.,.025,.06)}){
    if(run.stop())break;
    const bool coarse=std::abs(spacing-field->spacing)<1e-8;
    const auto until=run.until(Clock::now()+(deadline-Clock::now())*(coarse?1:2)/3);
    Guide oriented(*r.grid,{car[2],car[3]},until);
    const auto fine=coarse?std::optional<ClearanceField>{}:oriented.field(spacing);
    if(!coarse && !fine)continue;
    // If no kinematic path has reached the goal, first establish connectivity
    // at the fine scale. Refinement can use the rest of the same solve budget.
    const double stop_cost=(!coarse && !best)? .5 : 1.65;
    auto route=oriented.oriented_route(coarse?*field:*fine,a,b,car[3]/2.,r.allow_reverse,stop_cost);
    if(route.empty())continue;
    auto guide_plan=guided_plan(r,route.front(),route.back(),{},route);
    if(!best && certify(r,guide_plan,deadline,cancel).executable)consider(guide_plan);
    auto fit=search_detail::single_channel_motion(r,guide_plan,best?run.until(deadline-refit_time):run);
    const bool connected=bool(fit);
    consider(std::move(fit));
    if(connected)break;
  }
  if(best && !run.stop() && single_execution_cost(*best)>duration(*best)+15.){
    auto shortened=search_detail::single_channel_motion(r,*best,run.until(deadline-refit_time));
    consider(std::move(shortened));
  }
  return best;
}

} // namespace

double single_passage_cost(const Plan& plan)
{
  return single_execution_cost(plan);
}

bool prefer_single_passage(const Plan& candidate,const Plan& incumbent)
{
  const auto quality=[](const Plan& plan){
    const auto cost=passage_cost(plan);
    return std::tuple{cost.backward_m>1e-4,cost.auxiliary,cost.seconds};
  };
  return quality(candidate)<quality(incumbent);
}

std::optional<AssemblyDistanceMatrix> coarse_dock_distances(
  const GridSnapshot& grid, const std::vector<Pose2d>& starts, const std::vector<Pose2d>& docks,
  double half_width, Clock::time_point deadline, const Cancel& cancel)
{
  if (starts.empty() || starts.size() != docks.size() || !std::isfinite(half_width) || half_width <= 0. ||
    !std::all_of(starts.begin(), starts.end(), finite) || !std::all_of(docks.begin(), docks.end(), finite))
    return std::nullopt;
  const Run run{deadline, cancel};
  const auto field = clearance_field(grid, .25, run);
  if (!field) return std::nullopt;
  const auto count = starts.size();
  std::vector<std::pair<double, int>> source(count), target(count);
  for (std::size_t i = 0; i < count; ++i) {
    source[i] = distance_anchor(*field, starts[i], half_width);
    target[i] = distance_anchor(*field, docks[i], half_width);
    if (source[i].second < 0 || target[i].second < 0) return std::nullopt;
  }
  AssemblyDistanceMatrix result(count, std::vector<double>(count));
  for (std::size_t column = 0; column < count; ++column) {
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
    for (std::size_t row = 0; row < count; ++row)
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
  std::optional<std::array<double, 2>> shape, bool refine, bool align_at_dock)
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
    auto attempt = [&](DockAnchor a, DockAnchor b, const Route& route) {
        auto plan = guided_plan(request, a, b, route);
        result.audits.push_back(certify(request, plan, deadline, cancel));
        if (result.audits.back().executable) {
          if (refine) result.plan = smooth_guide(request, plan, guide.collision(), run);
          if (align_at_dock) {
            const auto terminal_fit = run.until(Clock::now() + std::chrono::milliseconds(300));
            result.dock_alignment_plan = smooth_guide(request, plan, guide.collision(), terminal_fit, true);
          }
          if (result.plan) result.coarse_plan = std::move(plan);
          else result.plan = std::move(plan);
        }
        return result.plan.has_value() || result.audits.size() == 8 || run.stop();
      };
    for (auto a : starts) for (auto b : goals) {
      if (run.stop() || (guide.segment_clear(a.position, b.position) && attempt(a, b, {a.position, b.position})))
        return result;
    }
    if (starts.empty() || goals.empty()) return result;
    const auto field = guide.field();
    if (!field) return result;
    const double radius = guide.radius();
    for (double threshold : {radius + .5 * field->resolution, .88 * radius, .73 * radius}) {
      for (auto a : starts) for (auto b : goals) {
        if (run.stop()) return result;
        const auto route = guide.grid_route(*field, a.position, b.position, threshold);
        if (route && attempt(a, b, *route)) return result;
      }
    }
  } catch (const std::exception& e) {
    result.audits.push_back({false, e.what()});
  }
  return result;
}

std::optional<Plan> single_vehicle_aisle_guide(const Request& request, Clock::time_point deadline,
                                             const Cancel& cancel, std::string& reason,bool passage_quality)
{
  if(passage_quality){
    auto plan=forward_passage_guide(request,deadline,cancel);
    if(!plan)reason="NO_CERTIFIED_FORWARD_PASSAGE";
    return plan;
  }
  const Run run{deadline,cancel};
  auto coarse=guide_assembly_approach(request,run.until(Clock::now()+std::chrono::milliseconds(300)).end,
                                      cancel,std::nullopt,false);
  if(coarse.plan)return coarse.plan;
  const auto& shape=request.vehicles.front();
  auto start=request.start.reference,goal=request.goal.reference;
  start.yaw=request.start.heading[0];
  if(request.goal.constrain_heading[0])goal.yaw=request.goal.heading[0];
  std::optional<Plan> best;
  const auto fine=std::clamp(shape[3]/22.,.025,.06);
  for(double spacing:{std::clamp(shape[3]/8.,.065,.12),fine}){
    const auto now=Clock::now();
    const auto level=run.until(spacing!=fine?now+(deadline-now)/3:best?now+(deadline-now)*6/8:deadline);
    Guide guide(*request.grid,{shape[2],shape[3]},level);
    const auto field=guide.field(spacing);
    if(!field){reason="GUIDE_BUDGET";continue;}
    auto route=guide.oriented_route(*field,start,goal,shape[3]/2.,request.allow_reverse);
    if(route.empty()){reason=level.stop()?"GUIDE_BUDGET":"NO_CONNECTED_BODY_POSE";continue;}
    auto plan=guided_plan(request,route.front(),route.back(),{},route);
    const auto audit=certify(request,plan,deadline,cancel);
    if(!audit.executable){reason=audit.reason;continue;}
    if(!best || duration(plan)<duration(*best))best=std::move(plan);
    double spin=0.;
    for(const auto& ph:best->phases)if(ph.kind==Kind::Motion && ph.mode==Mode::S)
      spin+=std::abs(search_detail::delta(ph.heading0[0],ph.heading1[0]));
    if(spin<=std::abs(search_detail::delta(start.yaw,goal.yaw))+1e-6)break;
  }
  return best;
}

Result solve_assembly_approach(const Request& request, Clock::time_point deadline,
                               const Cancel& cancel, const SolveOptions& options)
{
  const auto start = Clock::now();
  const auto guide_deadline = std::min(deadline, start + std::chrono::seconds(5));
  auto guide = guide_assembly_approach(request, guide_deadline, cancel);
  if (guide.plan && (!options.accept_route || options.accept_route(*guide.plan, deadline, cancel))) {
    Result result;
    result.plan = std::move(guide.plan);
    result.status = "CERTIFIED_POLICY_COMPLIANT";
    result.reason = "CERTIFIED_LOCAL_STAGE";
    result.first_certified_s = result.first_policy_compliant_s =
      std::chrono::duration<double>(Clock::now() - start).count();
    return result;
  }
  auto result = solve(request, deadline, cancel, options);
  for (const auto& audit : guide.audits) result.trace.push_back("ASSEMBLY_GUIDE:" + audit.reason);
  return result;
}
}  // namespace fwis_hybrid_joint

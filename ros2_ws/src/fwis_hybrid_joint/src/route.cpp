#include "fwis_hybrid_joint/route.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fwis_hybrid_joint
{
bool valid_route_gate(const RouteGate & gate)
{
  return std::all_of(gate.begin(), gate.end(), [](double v) {return std::isfinite(v);}) &&
         gate[0] < gate[1] && gate[2] < gate[3];
}

namespace
{
std::array<Quintic, 2> split(Quintic coefficients)
{
  std::array<Quintic, 2> halves;
  halves[0].front() = coefficients.front();
  halves[1].back() = coefficients.back();
  for (size_t level = 1; level < coefficients.size(); ++level) {
    const auto last = coefficients.size() - 1 - level;
    for (size_t i = 0; i <= last; ++i) {
      coefficients[i] = .5 * coefficients[i] + .5 * coefficients[i + 1];
    }
    halves[0][level] = coefficients.front();
    halves[1][last] = coefficients[last];
  }
  return halves;
}

bool contains(const RouteGate & g, double x, double y, double guard)
{
  return g[0] + guard <= x && x <= g[1] - guard && g[2] + guard <= y && y <= g[3] - guard;
}

class GateWitnesses
{
public:
  GateWitnesses(const std::vector<RouteGate> & gates, Clock::time_point deadline,
    const Cancel & cancel, std::size_t next) :
    gates_(gates), deadline_(deadline), cancel_(cancel), next_(next) {}

  bool reached() const {return next_ == gates_.size();}
  bool expired() const {return expired_;}
  std::size_t next() const {return next_;}

  void visit(const Quintic & x, const Quintic & y, double guard, unsigned depth = 0)
  {
    if (reached() || expired_) {return;}
    if (Clock::now() >= deadline_ || (cancel_ && cancel_())) {
      expired_ = true;
      return;
    }
    witness(x.front(), y.front(), guard);
    if (reached()) {return;}

    // Bernstein control hulls bound each coordinate over the whole piece.
    // Only an evaluated endpoint can witness a visit. A box overlap alone
    // never proves that the path entered a gate or that it did so in order.
    const auto & gate = gates_[next_];
    const auto [xmin, xmax] = std::minmax_element(x.begin(), x.end());
    const auto [ymin, ymax] = std::minmax_element(y.begin(), y.end());
    if (*xmin > gate[1] - guard || *xmax < gate[0] + guard ||
      *ymin > gate[3] - guard || *ymax < gate[2] + guard)
    {
      return;
    }
    if (depth == 18) {
      witness(x.back(), y.back(), guard);
      return;
    }
    const auto x_half = split(x);
    const auto y_half = split(y);
    visit(x_half[0], y_half[0], guard, depth + 1);
    visit(x_half[1], y_half[1], guard, depth + 1);
  }

private:
  void witness(double x, double y, double guard)
  {
    while (!reached() && contains(gates_[next_], x, y, guard)) {++next_;}
  }

  const std::vector<RouteGate> & gates_;
  Clock::time_point deadline_;
  const Cancel & cancel_;
  size_t next_{};
  bool expired_{};
};
}  // namespace

std::size_t advance_route(const std::vector<RouteGate> & gates, std::size_t next,
  const Phase & phase, Clock::time_point deadline, const Cancel & cancel)
{
  if (next>=gates.size())return gates.size();
  GateWitnesses search(gates, deadline, cancel, next);
  for (const auto & piece : phase.pieces) {
      double scale = 1.;
      for (const auto & coord : {piece.x, piece.y}) {
        for (double value : coord) {
          if (!std::isfinite(value)) {return next;}
          scale = std::max(scale, std::abs(value));
        }
      }
      search.visit(piece.x, piece.y, 512. * std::numeric_limits<double>::epsilon() * scale);
      if (search.expired()) {return next;}
      if (search.reached()) {break;}
  }
  return search.next();
}

bool route_satisfied(const std::vector<RouteGate> & gates, const Plan & plan,
  Clock::time_point deadline, const Cancel & cancel)
{
  if (!std::all_of(gates.begin(), gates.end(), valid_route_gate)) {return false;}
  std::size_t next=0;
  for (const auto & phase : plan.phases) {
    next=advance_route(gates,next,phase,deadline,cancel);
    if (next==gates.size()) return true;
  }
  return gates.empty();
}
}  // namespace fwis_hybrid_joint

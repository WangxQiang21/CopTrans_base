#include "single_junction.hpp"
#include "channel_spline.hpp"

#include <Eigen/Cholesky>
#include <unsupported/Eigen/Splines>

namespace fwis_hybrid_joint::search_detail
{
namespace
{
using Eigen::MatrixXd;
using Eigen::VectorXd;
using Spline = Eigen::Spline<double, 2, 5>;

// Sample by distance, or by the time needed along the incoming guide. In the
// latter chart the spline can drive faster on straights than in high-yaw-rate bends.
Route stations(
  const Route & guide, const std::vector<double> & s, int count,
  const Limits & limits, bool adaptive)
{
  std::vector<double> clock = s;
  if (adaptive && s.size() > 2) {
    const int n = std::clamp(int(s.back() / .09), 8, 400);
    Route p;
    for (int i = 0; i <= n; ++i) {
      p.push_back(interpolate(guide, double(i) / n));
    }
    std::vector<double> weight(n, 1.);
    for (int i = 1; i < n; ++i) {
      const double a = std::atan2(p[i].y - p[i - 1].y, p[i].x - p[i - 1].x);
      const double b = std::atan2(p[i + 1].y - p[i].y, p[i + 1].x - p[i].x);
      const double k = std::min(1. / limits.radius, std::abs(delta(a, b)) * n / s.back());
      weight[i] = std::max(1., k * limits.speed / limits.yaw_rate);
    }
    std::vector<double> elapsed(n + 1);
    for (int i = 0; i < n; ++i) {
      double w = 0.;
      for (int j = -5; j <= 5; ++j) {
        w += (6 - std::abs(j)) * weight[std::clamp(i + j, 0, n - 1)] / 36.;
      }
      elapsed[i + 1] = elapsed[i] + w;
    }
    for (std::size_t i = 0; i < s.size(); ++i) {
      const double u = s[i] / s.back() * n;
      const int j = std::min(int(u), n - 1);
      clock[i] = elapsed[j] + (u - j) * (elapsed[j + 1] - elapsed[j]);
    }
  }
  Route samples;
  std::size_t j = 1;
  for (int i = 0; i < count; ++i) {
    const double t = clock.back() * i / (count - 1);
    while (j + 1 < clock.size() && clock[j] < t) {++j;}
    const double f = (t - clock[j - 1]) / (clock[j] - clock[j - 1]);
    samples.push_back(
      {guide[j - 1].x + f * (guide[j].x - guide[j - 1].x),
        guide[j - 1].y + f * (guide[j].y - guide[j - 1].y)});
  }
  return samples;
}

// Each sampled position or derivative is an affine function of the free control
// ordinates. The endpoint positions and both travel tangents are exact.
struct Field {MatrixXd basis; VectorXd offset;};
struct JunctionFit
{
  int samples, vars;
  double bound, margin, chassis_offset;
  std::array<Field, 4> field;
  MatrixXd controls, hessian;
  VectorXd anchor, target, linear;
  const NearbyGaps & nearby;

  JunctionFit(
    const Request & r, const Route & points, int n, int gear, double step, double length,
    const NearbyGaps & obstacles)
  : samples(int(points.size())), vars(2 * n + 4), bound(.97 / r.limits.radius),
    margin(std::clamp(.02 * r.limits.radius, .008, .025)), chassis_offset(gear < 0 ? pi : 0.),
    controls(MatrixXd::Zero(2 * (n + 5), vars)), anchor(VectorXd::Zero(2 * (n + 5))),
    target(2 * samples), nearby(obstacles)
  {
    const int nc = n + 5;
    const auto tail = points.back();
    const auto first = points.front();
    anchor.segment<2>(0) << first.x, first.y;
    anchor.segment<2>(2) = anchor.head<2>();
    anchor.tail<2>() << tail.x, tail.y;
    anchor.segment<2>(2 * (nc - 2)) = anchor.tail<2>();
    int col = 0;
    for (int i = 1; i < nc - 1; ++i) {
      if (i == 1 || i == nc - 2) {
        const double heading = chassis_offset + (i == 1 ? r.start.heading[0] : r.goal.heading[0] + pi);
        controls.block<2, 1>(2 * i, col++) << std::cos(heading), std::sin(heading);
      } else {
        controls.block<2, 2>(2 * i, col).setIdentity();
        col += 2;
      }
    }

    Spline::KnotVectorType knots(n + 11);
    knots.head(6).setZero();
    for (int j = 1; j < n; ++j) {knots[5 + j] = j;}
    knots.tail(6).setConstant(n);
    for (auto & f:field) {
      f.basis = MatrixXd::Zero(2 * samples, vars);
      f.offset = VectorXd::Zero(2 * samples);
    }
    for (int i = 0; i < samples; ++i) {
      const double u = double(i) * n / (samples - 1);
      const int span = Spline::Span(u, 5, knots);
      const auto basis = Spline::BasisFunctionDerivatives(u, 3, 5, knots);
      target.segment<2>(2 * i) << points[i].x, points[i].y;
      for (int d = 0; d <= 3; ++d) {
        auto & f = field[d];
        for (int k = 0; k <= 5; ++k) {
          const int row = 2 * (span - 5 + k);
          f.basis.middleRows(2 * i, 2) += basis(d, k) * controls.middleRows(row, 2);
          f.offset.segment<2>(2 * i) += basis(d, k) * anchor.segment<2>(row);
        }
      }
    }
    const double h = length / n;
    const double w2 = .015 * std::pow(step, 4) / std::pow(h, 4);
    const double w3 = .001225 * std::pow(step, 6) / std::pow(h, 6);
    const auto & b = field[0]; const auto & a = field[2]; const auto & j = field[3];
    hessian = b.basis.transpose() * b.basis + w2 * a.basis.transpose() * a.basis + w3 *
      j.basis.transpose() * j.basis;
    linear = b.basis.transpose() * (target - b.offset) - w2 * a.basis.transpose() * a.offset - w3 *
      j.basis.transpose() * j.offset;
  }

  // Use only violated inequalities in the local least-squares step. SAT
  // gradients account for the rotating chassis, in addition to its centre.
  double violations(
    const VectorXd & x, MatrixXd * gram = nullptr,
    VectorXd * gradient = nullptr) const
  {
    const auto & b = field[0]; const auto & v = field[1]; const auto & a = field[2];
    const VectorXd p = b.offset + b.basis * x, vel = v.offset + v.basis * x,
      acc = a.offset + a.basis * x;
    double squared = 0.;
    std::vector<FootprintGap> gaps;
    Eigen::RowVectorXd row(vars);
    auto add = [&](double residual) {
        squared += residual * residual;
        if (gram) {
          gram->selfadjointView<Eigen::Lower>().rankUpdate(row.transpose());
          gradient->noalias() += residual * row.transpose();
        }
      };
    for (int k = 0; k < samples; ++k) {
      const int i = 2 * k;
      const double vx = vel[i], vy = vel[i + 1], ax = acc[i], ay = acc[i + 1];
      const double norm2 = std::max(1e-10, vx * vx + vy * vy), norm3 = norm2 * std::sqrt(norm2);
      const double curve = (vx * ay - vy * ax) / norm3;
      if (std::abs(curve) > bound) {
        if (gram) {
          row =
            (ay * v.basis.row(i) - ax * v.basis.row(i + 1) + vx * a.basis.row(i + 1) - vy *
            a.basis.row(i)) / norm3 -
            (3. * curve / norm2) * (vx * v.basis.row(i) + vy * v.basis.row(i + 1));
          if (curve < 0.) {row = -row;}
        }
        add(std::abs(curve) - bound);
      }
      gaps.clear();
      nearby({p[i], p[i + 1], std::atan2(vy, vx) + chassis_offset}, margin, gaps);
      for (const auto & g:gaps) {
        if (gram) {
          row = -g.dx * b.basis.row(i) - g.dy * b.basis.row(i + 1) -
            (g.dyaw / norm2) * (vx * v.basis.row(i + 1) - vy * v.basis.row(i));
        }
        add(margin - g.value);
      }
    }
    return squared;
  }

  std::optional<VectorXd> solve(const Run & run) const
  {
    VectorXd x = hessian.ldlt().solve(linear);
    if (!x.allFinite()) {return std::nullopt;}
    auto loss = [&](const VectorXd & at) {return .5 * at.dot(hessian * at) - linear.dot(at);};
    for (double weight:{1., 60., 2000., 30000.}) {
      for (int iteration = 0; iteration < 14; ++iteration) {
        if (run.stop()) {return std::nullopt;}
        MatrixXd gram = MatrixXd::Zero(vars, vars); VectorXd gradient = VectorXd::Zero(vars);
        const double prior = violations(x, &gram, &gradient);
        if (prior < 1e-9) {return x;}
        MatrixXd matrix = hessian;
        matrix.triangularView<Eigen::Lower>() += weight * gram;
        const VectorXd direction = matrix.ldlt().solve(linear - hessian * x - weight * gradient);
        if (!direction.allFinite()) {return std::nullopt;}
        const double initial = loss(x) + .5 * weight * prior;
        bool improved = false;
        for (double a = 1.; a >= 1. / 256.; a *= .5) {
          const VectorXd next = x + a * direction;
          if (loss(next) + .5 * weight * violations(next) < initial - 1e-11) {
            x = next; improved = true; break;
          }
        }
        if (!improved) {break;}
      }
    }
    return x;
  }
};
}

std::optional<Phase> rolling_junction(
  const Request & r, const Route & guide, int gear, const NearbyGaps & nearby,
  const Run & run, bool adaptive_clock)
{
  if (guide.size() < 2 || run.stop()) {return std::nullopt;}
  std::vector<double> s{0.};
  for (std::size_t i = 1; i < guide.size(); ++i) {
    s.push_back(s.back() + distance(guide[i - 1], guide[i]));
  }
  const double length = s.back(), scale = r.limits.radius / .9;
  if (length <= 1e-4 || !(scale > 0.)) {return std::nullopt;}
  const int spans = std::clamp(int(std::ceil(length / (.55 * scale))), 2, 64);
  auto points = stations(guide, s, 8 * spans + 1, r.limits, adaptive_clock);
  JunctionFit fit(r, points, spans, gear, scale, length, nearby);
  auto solution = fit.solve(run);
  if (!solution) {return std::nullopt;}
  const VectorXd p = fit.anchor + fit.controls * (*solution);
  std::vector<double> x(spans + 5), y(spans + 5);
  for (int i = 0; i < spans + 5; ++i) {
    x[i] = p[2 * i];y[i] = p[2 * i + 1];
  }
  const auto bx = hybrid_channel::bezier_spans(std::move(x), spans);
  const auto by = hybrid_channel::bezier_spans(std::move(y), spans);
  Phase phase; phase.mode = Mode::A; phase.gear.fill(gear);
  phase.heading0 = r.start.heading; phase.heading1 = r.goal.heading;
  phase.duration = std::max(r.limits.min_motion_duration, length / (.875 * r.limits.speed));
  phase.cruise_ramp_fraction = .125;
  for (int i = 0; i < spans; ++i) {
    phase.pieces.push_back({bx[i], by[i], {}});
  }
  return phase;
}
}

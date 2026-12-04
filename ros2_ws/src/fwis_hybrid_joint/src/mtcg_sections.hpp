#pragma once
#include <map>

#include "fwis_hybrid_joint/model.hpp"

namespace fwis_hybrid_joint {
class SeedGeometry;
namespace search_detail { struct Run; }
}

namespace fwis_hybrid_joint::mtcg {

// A portal cuts across a map corridor. The shift is a trial offset, not a
// clearance certificate. A zero shift fixes a gate or a task endpoint.
struct Station { double x, y, tangent, shift, cargo_yaw, yaw_per_metre; };
struct Relation {
  std::size_t from, to;
  Phase motion;
};
struct Assessment {
  double construction_s{}, assessment_s{};
  std::vector<Relation> trials;
  std::vector<std::size_t> spatially_certified;
  std::size_t screened_out{}, swept{}, inconclusive{};
  std::map<std::string,std::size_t> rejections;
  std::size_t station_count{};
  bool complete{};
};

// Offline spatial reachability. A same-station S edge only reorients the
// chassis. No relation authorizes execution or assigns a phase clock.
Assessment analyze(const Request&, const std::vector<Station>&, bool prefilter,
                   Clock::time_point deadline, const Cancel& cancel = {});
// Build directed sections of one jointly fitted corridor. Each shared spline
// control affects the entry and exit on both sides of a portal.
Assessment analyze_joint(const Request&,const std::vector<Station>&,bool,Clock::time_point,SeedGeometry&);
// Moving sections cut from one C4 spline share a single clock between true
// stops. Every reconstructed plan must pass the independent full certificate.
Result time_joint(const Request&, const Plan&, Clock::time_point, SeedGeometry&);
void adjust_cruise_timing(const Request&, Phase&, const search_detail::Run&,
                          std::size_t first_gate, std::size_t required_gate);

struct Connection {
  std::vector<std::size_t> edges;
  std::size_t furthest{}, earliest{}, meeting{};
  bool complete{};
};
Connection connect(const Request&, const Assessment&, std::size_t stations, Clock::time_point deadline);
// Replace contiguous A driving edges in this witness by a shared spatial
// spline and clock. The resulting geometry always requires a fresh proof.
Plan join_cruises(const Request&, const Plan&, Clock::time_point deadline);
}

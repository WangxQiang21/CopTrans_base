#pragma once

#include "fwis_hybrid_joint/model.hpp"

namespace fwis_hybrid_joint {
// Keeps the existing rectangular checker for vehicles and handles a possibly
// concave cargo outline as the exact union of triangles in the cargo frame.
class FormationCollision {
public:
  FormationCollision(const Request&, const CargoPolygon& polygon, bool use_rigid_layout = false);
  fwis_planning_core::CollisionResult check(
    Pose2d reference, const double* headings, std::size_t count, double padding = 0.) const;
  bool rectangular_translation_clear(Pose2d midpoint,const Headings&,std::size_t count,
                                    fwis_planning_core::Point2d half_travel,double padding) const;
  double polygon_radius() const noexcept { return radius_; }
  const char* reason(fwis_planning_core::CollisionReason collision) const noexcept;

private:
  using Point = fwis_planning_core::Point2d;
  struct OccupiedRun {std::size_t first,last,component;};
  bool polygon_clear(const CargoPolygon&,Pose2d reference,double padding) const;

  fwis_planning_core::CollisionKernel bodies_;
  Point origin_;
  double resolution_, right_, top_, radius_{};
  CargoPolygon polygon_;
  CargoPolygon replay_polygon_;
  double replay_padding_{};
  std::vector<std::vector<OccupiedRun>> occupied_rows_;
  std::vector<Point> occupied_components_;
};
}

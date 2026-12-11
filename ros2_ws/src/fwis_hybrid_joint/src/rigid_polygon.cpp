#include "fwis_hybrid_joint/formation_collision.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace fwis_hybrid_joint {
namespace {
using fwis_planning_core::Point2d;
using Triangle = std::array<Point2d, 3>;

long double turn(Point2d a, Point2d b, Point2d c) {
  const long double ax = a.x, ay = a.y;
  return (b.x - ax) * (c.y - ay) - (b.y - ay) * (c.x - ax);
}

bool on_segment(Point2d a, Point2d b, Point2d p) {
  return turn(a, b, p) == 0 && std::min(a.x,b.x) <= p.x && p.x <= std::max(a.x,b.x) &&
    std::min(a.y,b.y) <= p.y && p.y <= std::max(a.y,b.y);
}

bool segments_intersect(Point2d a, Point2d b, Point2d c, Point2d d) {
  const auto ac=turn(a,b,c), ad=turn(a,b,d), ca=turn(c,d,a), cb=turn(c,d,b);
  if (on_segment(a,b,c) || on_segment(a,b,d) || on_segment(c,d,a) || on_segment(c,d,b))
    return true;
  return ac != 0 && ad != 0 && ca != 0 && cb != 0 &&
    ((ac < 0) != (ad < 0)) && ((ca < 0) != (cb < 0));
}

bool inside_triangle(Point2d p, const Triangle& t) {
  return turn(t[0],t[1],p) >= 0 && turn(t[1],t[2],p) >= 0 && turn(t[2],t[0],p) >= 0;
}

std::vector<Triangle> triangulate(CargoPolygon vertices) {
  if (vertices.size() > 3 && vertices.front().x == vertices.back().x &&
      vertices.front().y == vertices.back().y)
    vertices.pop_back();
  if (vertices.size() < 3) throw std::invalid_argument("cargo polygon needs at least three vertices");
  long double area = 0;
  for (std::size_t i=0; i<vertices.size(); ++i) {
    const auto a=vertices[i], b=vertices[(i+1)%vertices.size()];
    if (!std::isfinite(a.x) || !std::isfinite(a.y) || (a.x==b.x && a.y==b.y))
      throw std::invalid_argument("invalid cargo polygon vertex");
    area += static_cast<long double>(a.x)*b.y-static_cast<long double>(a.y)*b.x;
    for (std::size_t j=i+2; j<vertices.size(); ++j) {
      if (i==0 && j+1==vertices.size()) continue;
      if (segments_intersect(a,b,vertices[j],vertices[(j+1)%vertices.size()]))
        throw std::invalid_argument("cargo polygon edges intersect");
    }
  }
  if (area == 0) throw std::invalid_argument("cargo polygon has zero area");
  if (area < 0) std::reverse(vertices.begin(), vertices.end());
  std::vector<Triangle> triangles;
  while (vertices.size()>3) {
    bool found=false;
    for (std::size_t i=0; i<vertices.size(); ++i) {
      const std::size_t prev=(i+vertices.size()-1)%vertices.size(), next=(i+1)%vertices.size();
      const Triangle t{vertices[prev],vertices[i],vertices[next]};
      const auto bend=turn(t[0],t[1],t[2]);
      if (bend == 0 && on_segment(t[0],t[2],t[1])) {
        vertices.erase(vertices.begin()+i);
        found=true;
        break;
      }
      if (bend <= 0) continue;
      bool blocked=false;
      for (std::size_t j=0; j<vertices.size() && !blocked; ++j)
        if (j!=prev && j!=i && j!=next) blocked=inside_triangle(vertices[j],t);
      if (blocked) continue;
      triangles.push_back(t);
      vertices.erase(vertices.begin()+i);
      found=true;
      break;
    }
    if (!found) throw std::invalid_argument("unable to triangulate cargo polygon");
  }
  if (turn(vertices[0],vertices[1],vertices[2]) > 0)
    triangles.push_back({vertices[0],vertices[1],vertices[2]});
  if (triangles.empty()) throw std::invalid_argument("cargo polygon is degenerate");
  return triangles;
}

// The polygon is validated as simple before this crossing test is used.
bool inside(Point2d point,const CargoPolygon& outline) {
  bool found=false;
  for(std::size_t i=0;i<outline.size();++i){
    const auto a=outline[i],b=outline[(i+1)%outline.size()];
    if((a.y>point.y)!=(b.y>point.y) &&
       point.x<a.x+(point.y-a.y)*(b.x-a.x)/(b.y-a.y))found=!found;
  }
  return found;
}
} // namespace

FormationCollision::FormationCollision(const Request& r, const CargoPolygon& polygon,bool use_rigid_layout)
: bodies_(*r.grid,r.vehicles,polygon.empty()?r.cargo:std::nullopt,use_rigid_layout),origin_(r.grid->origin()),
  resolution_(r.grid->resolution()),right_(origin_.x+r.grid->width()*resolution_),
  top_(origin_.y+r.grid->height()*resolution_)
{
  if (polygon.empty() && r.replay_cargo_polygon.empty()) return;
  if(!std::isfinite(r.replay_cargo_padding) || r.replay_cargo_padding<0.)
    throw std::invalid_argument("invalid map-aligned cargo reserve");
  replay_padding_=r.replay_cargo_padding;
  auto outline=[&](CargoPolygon vertices){
    if(vertices.empty())return vertices;
    triangulate(vertices);
    if(vertices.front().x==vertices.back().x && vertices.front().y==vertices.back().y)vertices.pop_back();
    for(const auto& p:vertices)radius_=std::max(radius_,std::hypot(p.x,p.y));
    return vertices;
  };
  polygon_=outline(polygon);
  replay_polygon_=outline(r.replay_cargo_polygon);
  if (!std::isfinite(radius_)) throw std::invalid_argument("invalid cargo polygon radius");

  // Store occupied runs and join vertically overlapping runs. One original
  // cell per component witnesses strict containment by the payload.
  occupied_rows_.resize(r.grid->height());
  std::vector<std::size_t> parents;
  std::vector<Point> witnesses;
  auto root=[&](std::size_t i){
    while(i!=parents[i]){parents[i]=parents[parents[i]];i=parents[i];}
    return i;
  };
  for(std::size_t row=0;row<r.grid->height();++row){
    auto& runs=occupied_rows_[row];
    for(std::size_t col=0;col<r.grid->width();){
      if(!r.grid->occupied(col,row)){++col;continue;}
      const auto first=col++;
      while(col<r.grid->width() && r.grid->occupied(col,row))++col;
      runs.push_back({first,col-1,parents.size()});
      witnesses.push_back({origin_.x+(first+.5)*resolution_,origin_.y+(row+.5)*resolution_});
      parents.push_back(parents.size());
    }
    if(!row)continue;
    const auto& previous=occupied_rows_[row-1];
    std::size_t begin=0;
    for(const auto& run:runs){
      while(begin<previous.size() && previous[begin].last<run.first)++begin;
      for(auto j=begin;j<previous.size() && previous[j].first<=run.last;++j)
        parents[root(run.component)]=root(previous[j].component);
    }
  }
  for(std::size_t i=0;i<parents.size();++i)if(root(i)==i)occupied_components_.push_back(witnesses[i]);
}

bool FormationCollision::polygon_clear(const CargoPolygon& outline,Pose2d reference,double padding) const {
  if(outline.empty())return true;
  const fwis_planning_core::Transform2d transform(reference);
  const double scale=1+std::abs(origin_.x)+std::abs(origin_.y)+std::abs(right_)+std::abs(top_)+radius_;
  const double guard=padding+128*std::numeric_limits<double>::epsilon()*scale;
  const double half=resolution_/2+guard;
  CargoPolygon world;
  world.reserve(outline.size());
  double xmin=right_,xmax=origin_.x,ymin=top_,ymax=origin_.y;
  for(const auto& p:outline){
    const auto q=transform.apply(p);
    if(!(origin_.x+guard<q.x && q.x<right_-guard && origin_.y+guard<q.y && q.y<top_-guard))
      return false;
    xmin=std::min(xmin,q.x);xmax=std::max(xmax,q.x);
    ymin=std::min(ymin,q.y);ymax=std::max(ymax,q.y);
    world.push_back(q);
  }
  const auto center_x=[&](std::size_t col){return origin_.x+(col+.5)*resolution_;};
  // An expanded occupied component overlaps the payload exactly if its
  // cells meet the outline, or if the component is wholly inside it.
  for(std::size_t i=0;i<world.size();++i){
    auto a=world[i],b=world[(i+1)%world.size()];
    if(a.y>b.y)std::swap(a,b);
    const auto first=std::max(0,int(std::floor((a.y-guard-origin_.y)/resolution_))-1);
    const auto last=std::min(int(occupied_rows_.size())-1,
                            int(std::floor((b.y+guard-origin_.y)/resolution_))+1);
    for(int row=first;row<=last;++row){
      const auto& runs=occupied_rows_[row];
      if(runs.empty())continue;
      const double y=origin_.y+(row+.5)*resolution_;
      if(y+half<a.y || y-half>b.y)continue;
      double lo=a.x,hi=b.x;
      if(a.y<b.y){
        const double dx=b.x-a.x,dy=b.y-a.y;
        lo=a.x+dx*(std::max(a.y,y-half)-a.y)/dy;
        hi=a.x+dx*(std::min(b.y,y+half)-a.y)/dy;
      }
      if(lo>hi)std::swap(lo,hi);
      const auto run=std::lower_bound(runs.begin(),runs.end(),lo-half,
        [&](const OccupiedRun& span,double x){return center_x(span.last)<x;});
      if(run!=runs.end() && center_x(run->first)<=hi+half)return false;
    }
  }
  for(const auto& p:occupied_components_)
    if(xmin<=p.x && p.x<=xmax && ymin<=p.y && p.y<=ymax && inside(p,world))return false;
  return true;
}

fwis_planning_core::CollisionResult FormationCollision::check(
    Pose2d reference, const double* headings, std::size_t count, double padding) const {
  if (!std::isfinite(padding) || padding<0) throw std::invalid_argument("invalid collision padding");
  if(!polygon_clear(polygon_,reference,padding) ||
     !polygon_clear(replay_polygon_,reference,padding+replay_padding_))
    return {fwis_planning_core::CollisionReason::cargo_map,0,0,1,0};
  auto result=bodies_.check(reference,headings,count,padding);
  result.map_queries+=!polygon_.empty();
  return result;
}

bool FormationCollision::rectangular_translation_clear(Pose2d midpoint,const Headings& heads,
    std::size_t count,Point2d half_travel,double padding) const {
  return polygon_.empty() && replay_polygon_.empty() &&
    bodies_.check_translation(midpoint,heads.data(),count,half_travel,padding).reason==
    fwis_planning_core::CollisionReason::clear;
}

const char* FormationCollision::reason(fwis_planning_core::CollisionReason collision) const noexcept {
  if (!polygon_.empty() && collision==fwis_planning_core::CollisionReason::cargo_map)
    return "CARGO_POLYGON_COLLISION";
  return fwis_planning_core::reason_name(collision);
}
} // namespace fwis_hybrid_joint

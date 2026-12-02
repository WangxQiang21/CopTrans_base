#include "action_search.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <queue>
#include <unordered_map>

namespace fwis_hybrid_joint {
namespace {
using Point=fwis_planning_core::Point2d;
using Box=std::array<double,4>;
constexpr double pi=3.14159265358979323846;
double turn(double a,double b){return std::remainder(b-a,2*pi);}
struct Axis {double x,y,reach;};

// At a fixed formation yaw the forbidden reference positions are the
// Minkowski sum of each occupied rectangle and the reflected envelope.
// Both shapes are rectangles, so four separating axes suffice.
struct Envelope {
  Point offset;
  double hx,hy,radius;
  explicit Envelope(const Request& r){
    const auto& cargo=*r.cargo;
    double left=cargo[0]-cargo[2]/2,right=cargo[0]+cargo[2]/2;
    double bottom=cargo[1]-cargo[3]/2,top=cargo[1]+cargo[3]/2;
    hx=(right-left)/2;hy=(top-bottom)/2;offset={(right+left)/2,(top+bottom)/2};
    radius=std::hypot(std::max(-left,right),std::max(-bottom,top));
  }
};

struct Placement {
  Point offset;
  std::array<Axis,4> axes;
  Placement(const Envelope& e,double yaw,double pad,Point travel={}){
    const double c=std::cos(yaw),s=std::sin(yaw);
    offset={c*e.offset.x-s*e.offset.y+travel.x/2,s*e.offset.x+c*e.offset.y+travel.y/2};
    axes={{{1,0,std::abs(c)*e.hx+std::abs(s)*e.hy+pad},
           {0,1,std::abs(s)*e.hx+std::abs(c)*e.hy+pad},
           {c,s,e.hx+pad},{-s,c,e.hy+pad}}};
    for(auto& a:axes)a.reach+=.5*std::abs(a.x*travel.x+a.y*travel.y);
  }
  // Intersect the obstacle's projection on each axis with a parametric
  // line. The retained interval is the part of the line inside the obstacle.
  bool blocked_interval(const Box& b,Point from,Point direction,double& lo,double& hi)const{
    const double x=from.x+offset.x-b[0],y=from.y+offset.y-b[1];
    for(const auto& a:axes){
      const double v=direction.x*a.x+direction.y*a.y,p=x*a.x+y*a.y;
      const double reach=a.reach+b[2]*std::abs(a.x)+b[3]*std::abs(a.y);
      if(std::abs(v)<1.e-12){if(std::abs(p)>reach)return false;continue;}
      const double centre=-p/v,half=reach/std::abs(v);
      lo=std::max(lo,centre-half);hi=std::min(hi,centre+half);
      if(lo>hi)return false;
    }
    return true;
  }
};

class Lattice {
  const Request& r_;
  const std::vector<Box>& obstacles_;
  const std::function<bool()>& stop_;
  Envelope envelope_;
  double margin_;
  double step_,left_,bottom_,right_,top_;
  int width_,height_,plane_;
  Point origin_;
  std::vector<double> angles_;
  using Mask=std::vector<std::uint8_t>;
  std::vector<Mask> layers_,turns_,near_wall_;
  std::vector<std::array<Mask,4>> translations_;
  Point point(int xy)const{return {origin_.x+step_*(xy%width_),origin_.y+step_*(xy/width_)};}
  bool inside(const Placement& p,Point q)const{
    const double x=q.x+p.offset.x,y=q.y+p.offset.y;
    return x-p.axes[0].reach>left_ && x+p.axes[0].reach<right_ &&
           y-p.axes[1].reach>bottom_ && y+p.axes[1].reach<top_;
  }
  bool line(Point from,Point to,double yaw,double margin)const{
    const Placement placement(envelope_,yaw,margin);
    if(!inside(placement,from)||!inside(placement,to))return false;
    for(const auto& b:obstacles_){
      double lo=0,hi=1;
      if(placement.blocked_interval(b,from,{to.x-from.x,to.y-from.y},lo,hi))return false;
    }
    return true;
  }
  bool pivot_clear(Point at,double yaw,double angle,int depth=0)const{
    const double mid=yaw+angle/2;
    // Every corner stays within this distance of its midpoint placement.
    const double pad=2*envelope_.radius*std::sin(std::abs(angle)/4)+margin_;
    if(line(at,at,mid,pad))return true;
    if(depth>=12 || stop_() || !line(at,at,mid,margin_))return false;
    return pivot_clear(at,yaw,angle/2,depth+1) && pivot_clear(at,mid,angle/2,depth+1);
  }
  void paint(Mask& blocked,double yaw,double padding,Point travel={})const{
    const Placement p(envelope_,yaw,padding,travel);
    for(int y=0;y<height_;++y){
      const auto row=point(y*width_);auto first=blocked.begin()+y*width_;
      const double cy=row.y+p.offset.y;
      if(cy-p.axes[1].reach<=bottom_ || cy+p.axes[1].reach>=top_){
        std::fill_n(first,width_,1);continue;
      }
      const double cx=row.x+p.offset.x;
      int a=std::clamp(int(std::floor((left_+p.axes[0].reach-cx)/step_))+1,0,width_);
      int b=std::clamp(int(std::ceil((right_-p.axes[0].reach-cx)/step_)),0,width_);
      std::fill(first,first+a,1);std::fill(first+b,first+width_,1);
    }
    for(const auto& box:obstacles_){
      const double cy=box[1]-p.offset.y,reach=box[3]+p.axes[1].reach;
      const int y0=std::max(0,int(std::ceil((cy-reach-origin_.y)/step_-1e-10)));
      const int y1=std::min(height_-1,int(std::floor((cy+reach-origin_.y)/step_+1e-10)));
      for(int y=y0;y<=y1;++y){
        double lo=0,hi=width_-1;
        if(!p.blocked_interval(box,point(y*width_),{step_,0},lo,hi))continue;
        const int x0=std::max(0,int(std::ceil(lo-1e-10)));
        const int x1=std::min(width_-1,int(std::floor(hi+1e-10)));
        if(x0<=x1)std::fill_n(blocked.begin()+y*width_+x0,x1-x0+1,1);
      }
    }
  }
  const Mask& occupancy(int h) {
    auto& mask=layers_[h];
    if(mask.empty()){
      mask.resize(plane_);
      paint(mask,angles_[h],margin_);
    }
    return mask;
  }
  const Mask& near_wall(int h) {
    auto& mask=near_wall_[h];
    if(mask.empty()){
      mask.resize(plane_);
      paint(mask,angles_[h],.18);
    }
    return mask;
  }
  const Mask& translation(int h,int family) {
    auto& mask=translations_[h][family];
    if(mask.empty()){
      const std::array<Point,4> steps{{{step_,0},{0,step_},{step_,step_},{-step_,step_}}};
      mask.resize(plane_);
      paint(mask,angles_[h],margin_,steps[family]);
    }
    return mask;
  }
  const Mask& rotation(int h) {
    auto& mask=turns_[h];
    if(mask.empty()){
      const double d=turn(angles_[h],angles_[(h+1)%angles_.size()]);
      const int n=std::max(1,int(std::ceil(std::abs(d)/(pi/24))));
      const double pad=margin_+2*envelope_.radius*std::sin(std::abs(d)/(4*n));
      mask.resize(plane_);
      for(int i=0;i<n;++i)paint(mask,angles_[h]+d*(i+.5)/n,pad);
    }
    return mask;
  }
  int heading(double yaw)const{
    return int(std::min_element(angles_.begin(),angles_.end(),[&](double a,double b){
      return std::abs(turn(yaw,a))<std::abs(turn(yaw,b));})-angles_.begin());
  }
  std::vector<int> connectors(const Pose2d& q,int h){
    std::vector<int> nodes;
    const int x0=std::lround((q.x-origin_.x)/step_),y0=std::lround((q.y-origin_.y)/step_);
    for(int y=std::max(0,y0-2);y<=std::min(height_-1,y0+2);++y)
      for(int x=std::max(0,x0-2);x<=std::min(width_-1,x0+2);++x){
        int xy=y*width_+x;
        if(!occupancy(h)[xy] && line({q.x,q.y},point(xy),q.yaw,margin_))nodes.push_back(h*plane_+xy);
      }
    return nodes;
  }
public:
  Lattice(const Request& r,const std::vector<Box>& obstacles,int headings,double spacing,
          const std::function<bool()>& stop):
    r_(r),obstacles_(obstacles),stop_(stop),envelope_(r),margin_(1.e-8),step_(spacing){
    const auto& map=*r.grid;
    left_=map.origin().x;bottom_=map.origin().y;
    right_=left_+map.width()*map.resolution();top_=bottom_+map.height()*map.resolution();
    width_=int(std::ceil((right_-left_)/step_));height_=int(std::ceil((top_-bottom_)/step_));
    origin_={left_+.5*step_,bottom_+.5*step_};
    for(int i=0;i<headings;++i)
      angles_.push_back(std::remainder(r.start.reference.yaw+2*pi*i/headings,2*pi));
    const double goal_yaw=r.goal.reference.yaw;
    if(std::abs(turn(angles_[heading(goal_yaw)],goal_yaw))>1.e-8)
      angles_.push_back(std::remainder(goal_yaw,2*pi));
    std::sort(angles_.begin(),angles_.end());
    plane_=0;
    if(width_>0 && height_>0 && std::uint64_t(width_)*height_*angles_.size()<=8500000)
      plane_=width_*height_;
  }
  bool initialize() {
    if(!plane_ || stop_())return false;
    layers_.resize(angles_.size());
    near_wall_.resize(angles_.size());
    translations_.resize(angles_.size());
    turns_.resize(angles_.size());
    return true;
  }
  int size()const{return plane_*angles_.size();}
  double spacing()const{return step_;}
  Pose2d pose(int id)const{
    const auto p=point(id%plane_);
    return {p.x,p.y,angles_[id/plane_]};
  }
  std::vector<int> endpoints(const Pose2d& p){return connectors(p,heading(p.yaw));}
  bool close_to_wall(int id){return near_wall(id/plane_)[id%plane_];}
  bool can_pivot()const{
    return std::all_of(r_.vehicles.begin(),r_.vehicles.end(),[&](const Footprint& f){
      return std::hypot(f[0],f[1])>=r_.limits.radius+1e-8;
    });
  }
  int translate(int id,int dx,int dy){
    const int h=id/plane_,xy=id%plane_,x=xy%width_,y=xy/width_;
    if(x+dx<0||x+dx>=width_||y+dy<0||y+dy>=height_)return -1;
    const int next=xy+dy*width_+dx;
    const int family=dy==0?0:dx==0?1:dx==dy?2:3;
    const int edge=(dy>0||(dy==0&&dx>0))?xy:next;
    if(occupancy(h)[next] ||
       (translation(h,family)[edge] &&
        !line(point(xy),point(next),angles_[h],margin_)))return -1;
    return h*plane_+next;
  }
  int rotate(int id,int direction){
    const int xy=id%plane_,h=id/plane_,count=angles_.size();
    const int next=(h+count+direction)%count,edge=direction>0?h:next;
    if(occupancy(next)[xy] ||
       (rotation(edge)[xy] &&
        !pivot_clear(point(xy),angles_[h],turn(angles_[h],angles_[next]))))return -1;
    return next*plane_+xy;
  }
  double next_heading(int id,int direction)const{
    const int count=angles_.size();
    return angles_[(id/plane_+count+direction)%count];
  }
  int curved_target(int id,int dx,int dy,int direction){
    const int xy=id%plane_,x=xy%width_+dx,y=xy/width_+dy,count=angles_.size();
    if(x<0||x>=width_||y<0||y>=height_)return -1;
    const int h=(id/plane_+count+direction)%count,point=y*width_+x;
    return occupancy(h)[point]?-1:h*plane_+point;
  }

};

constexpr std::array<std::pair<int,int>,8> directions{{
  {1,0},{0,1},{-1,0},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}}};

// This backward relaxation returns scalar priorities only. There are no
// parents, waypoints or mode decisions in this field.
std::vector<float> remaining_cost(Lattice& grid,const Pose2d& goal,const std::vector<int>& targets,
                                  double turn_cost,const search_detail::Run& run) {
  const auto infinity=std::numeric_limits<float>::infinity();
  std::vector<float> cost(grid.size(),infinity);
  using Entry=std::pair<float,int>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue;
  auto relax=[&](int to,double value){
    if(to<0 || static_cast<float>(value)>=cost[to])return;
    cost[to]=static_cast<float>(value);
    queue.emplace(cost[to],to);
  };
  for(int target:targets){
    const auto p=grid.pose(target);
    relax(target,std::hypot(p.x-goal.x,p.y-goal.y));
  }
  const bool pivot=grid.can_pivot();
  unsigned count=0;
  while(!queue.empty()){
    if((count++%128)==0 && run.stop())return {};
    const auto [value,at]=queue.top();
    queue.pop();
    if(value>cost[at])continue;
    const double penalty=grid.close_to_wall(at)?1.14:1.;
    for(auto [dx,dy]:directions)
      relax(grid.translate(at,dx,dy),value+grid.spacing()*std::hypot(dx,dy)*penalty);
    if(pivot)for(int dir:{-1,1}){
      const int next=grid.rotate(at,dir);
      if(next>=0)relax(next,value+turn_cost*std::abs(turn(grid.pose(next).yaw,grid.pose(at).yaw)));
    }
  }
  return cost;
}

using search_detail::ActionCandidates;
using search_detail::Run;
using search_detail::append_motion;
using search_detail::stationary_piece;
using search_detail::stationary_spin;
using search_detail::straight_motion;
using search_detail::time_linear_phase;

Headings body_headings(const Sample& state,std::size_t count) {
  Headings result{};
  for(std::size_t i=0;i<count;++i)result[i]=state.bodies[i].pose.yaw;
  return result;
}

struct MotionEdge {
  Phase move;
  std::optional<Phase> spin;
  bool pivot{};
  bool continuous{};
  bool curved{};
};

struct ActionLabel {
  int cell;
  std::size_t parent;
  Sample endpoint;
  MotionEdge edge;
  Pose2d block_start;
  double block_s{};
  double elapsed{};
  double switch_cost{};
  double cost() const {return elapsed+switch_cost;}
};

bool same_boundary(const ActionLabel& a,const ActionLabel& b,std::size_t n) {
  const auto& p=a.edge.move;
  const auto& q=b.edge.move;
  if(p.mode!=q.mode||p.gear!=q.gear||a.edge.pivot!=b.edge.pivot)return false;
  for(std::size_t i=0;i<n;++i){
    const auto& x=a.endpoint.bodies[i];
    const auto& y=b.endpoint.bodies[i];
    if(std::abs(turn(x.pose.yaw,y.pose.yaw))>1.e-8 ||
       std::abs(x.oblique_angle-y.oblique_angle)>1.e-8 ||
       std::abs(x.curvature-y.curvature)>1.e-8)return false;
  }
  return true;
}

class MotionSearch {
public:
  MotionSearch(const Request& request,Lattice& grid,const Run& run,ActionCandidates& output)
      : r_(request),grid_(grid),run_(run),output_(output),map_(request,request.cargo_polygon,true) {
    max_radius_=0.;
    for(const auto& f:r_.vehicles)max_radius_=std::max(max_radius_,std::hypot(f[0],f[1]));
    const auto origin=r_.grid->origin();
    const double map_scale=std::abs(origin.x)+std::abs(origin.y)+
      (r_.grid->width()+r_.grid->height())*r_.grid->resolution()+max_radius_+5.;
    margin_=256.*std::numeric_limits<double>::epsilon()*map_scale;
  }
  void search();
  std::size_t expanded{},checked{},swept{},complete{};
  double nearest{std::numeric_limits<double>::infinity()};
  std::optional<Plan> draft;
private:
  const Request& r_;
  Lattice& grid_;
  const Run& run_;
  ActionCandidates& output_;
  FormationCollision map_;
  std::deque<ActionLabel> nodes_;
  std::unordered_map<int,std::vector<std::size_t>> labels_;
  std::vector<float> remaining_;
  std::vector<int> targets_;
  using Entry=std::pair<double,std::size_t>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> queue_;
  double max_radius_{},margin_{};
  std::size_t best_at_{};

  Phase movement(Pose2d from,Pose2d to,bool pivot,Mode mode)const;
  void timing(Phase&,Pose2d from,Pose2d to,bool pivot)const;
  bool clear(const ActionLabel&,const MotionEdge&,const Sample& end,Pose2d to);
  void add(std::size_t from,int cell,Pose2d to,bool pivot,Mode mode,std::optional<Phase> fitted={});
  void rolling_turn(std::size_t from,int cell,Pose2d to);
  bool finish(std::size_t index);
};

void MotionSearch::timing(Phase& phase,Pose2d from,Pose2d to,bool pivot)const {
  const auto& l=r_.limits;
  double vmax=std::min(l.speed,l.wheel_speed);
  double amax=l.acceleration,jmax=l.jerk;
  if(l.cargo_center_speed>0.)vmax=std::min(vmax,l.cargo_center_speed);
  double measure=std::hypot(to.x-from.x,to.y-from.y);
  if(pivot){
    measure=std::abs(to.yaw-from.yaw);
    vmax=std::min(l.yaw_rate,vmax/max_radius_);
    if(l.yaw_acceleration>0.)amax=std::min(amax/max_radius_,l.yaw_acceleration);
    else amax/=max_radius_;
    if(l.yaw_jerk>0.)jmax=std::min(jmax/max_radius_,l.yaw_jerk);
    else jmax/=max_radius_;
  }else if(phase.mode==Mode::O && l.high_steer_speed>0.){
    const auto at=evaluate_geometry(r_,phase,0.);
    for(std::size_t i=0;i<r_.vehicles.size();++i)
      if(std::abs(at.bodies[i].oblique_angle)>l.high_steer_angle)vmax=std::min(vmax,l.high_steer_speed);
  }
  time_linear_phase(phase,measure,vmax,amax,jmax,l.min_motion_duration);
}

Phase MotionSearch::movement(Pose2d from,Pose2d to,bool pivot,Mode mode) const {
  Phase phase;
  phase.mode=mode;
  auto geometry=stationary_piece(from);
  for(int j=1;j<=5;++j){
    const double t=j/5.;
    geometry.x[j]=from.x+(to.x-from.x)*t;
    geometry.y[j]=from.y+(to.y-from.y)*t;
    geometry.yaw[j]=pivot?from.yaw+(to.yaw-from.yaw)*t:from.yaw;
  }
  phase.pieces.push_back(geometry);
  return phase;
}

bool MotionSearch::clear(const ActionLabel& from,const MotionEdge& edge,const Sample& end,Pose2d to) {
  const auto count=r_.vehicles.size();
  if(edge.spin && !run_.geometry->sweep(*edge.spin,run_.end,run_.cancel).executable)return false;
  if(edge.pivot || edge.curved || !r_.cargo_polygon.empty())
    return run_.geometry->sweep(edge.move,run_.end,run_.cancel).executable;
  const auto start=from.endpoint.reference;
  const Point half{.5*(to.x-start.x),.5*(to.y-start.y)};
  // Fixed yaw and fixed headings have an exact straight-edge sweep.
  return map_.rectangular_translation_clear({start.x+half.x,start.y+half.y,start.yaw},
    body_headings(end,count),count,half,margin_);
}

void MotionSearch::add(std::size_t parent,int cell,Pose2d to,bool pivot,Mode mode,std::optional<Phase> fitted) {
  if(run_.stop())return;
  const auto& from=nodes_[parent];
  const auto start=from.endpoint.reference;
  if(pivot||fitted)to.yaw=start.yaw+turn(start.yaw,to.yaw);
  else to.yaw=start.yaw;
  if(!pivot && std::hypot(to.x-start.x,to.y-start.y)<1.e-7)return;
  if(pivot && std::abs(to.yaw-start.yaw)<1.e-8)return;
  const auto count=r_.vehicles.size();
  auto move=fitted?std::move(*fitted):movement(start,to,pivot,mode);
  const auto previous=body_headings(from.endpoint,count);
  if(mode==Mode::O)move.heading0=move.heading1=previous;
  const auto natural=evaluate_geometry(r_,move,0.);
  for(std::size_t i=0;i<count;++i){
    const double change=mode==Mode::A?turn(previous[i],natural.bodies[i].pose.yaw):natural.bodies[i].oblique_angle;
    if(r_.allow_reverse && std::abs(change)>pi/2.)move.gear[i]=-1;
    if(mode==Mode::O && std::abs(std::remainder(change+(move.gear[i]<0?pi:0.),2*pi))>r_.limits.steer_angle)
      return;
  }
  if(!fitted)timing(move,start,to,pivot);
  auto end=evaluate_geometry(r_,move,1.);
  MotionEdge edge{std::move(move),std::nullopt,pivot,false,bool(fitted)};
  const auto entry=body_headings(evaluate_geometry(r_,edge.move,0.),count);
  for(std::size_t i=0;i<count;++i){
    if(std::abs(turn(previous[i],entry[i]))<=(parent==0 && mode==Mode::A?pi/180.:1.e-8))continue;
    edge.spin=stationary_spin(r_,from.endpoint,entry);
    break;
  }
  ActionLabel proposal{cell,parent,end,std::move(edge),start,0.,0.};
  auto& draft=proposal.edge;
  // Charge a mode change separately from its measured preparation time.
  proposal.switch_cost=from.switch_cost;
  if(draft.spin){
    proposal.switch_cost+=r_.limits.prepare_time*(parent?2.:1.);
  }else if(parent && from.edge.move.mode!=mode){
    proposal.switch_cost+=r_.limits.prepare_time;
  }

  if(parent && !draft.spin && !draft.curved && !from.edge.curved &&
     from.edge.pivot==pivot && from.edge.move.mode==mode &&
     from.edge.move.gear==draft.move.gear && !from.edge.move.pieces.empty()){
    const auto b=from.block_start;
    if(pivot){
      draft.continuous=(start.yaw-b.yaw)*(to.yaw-start.yaw)>0.;
    }else{
      const Point a{start.x-b.x,start.y-b.y},d{to.x-start.x,to.y-start.y};
      draft.continuous=a.x*d.x+a.y*d.y>0. &&
        std::abs(a.x*d.y-a.y*d.x)<1.e-8*std::hypot(a.x,a.y)*std::hypot(d.x,d.y);
    }
  }
  if(draft.continuous){
    proposal.block_start=from.block_start;
    auto combined=movement(proposal.block_start,to,pivot,mode);
    combined.gear=draft.move.gear;
    combined.heading0=combined.heading1=draft.move.heading0;
    timing(combined,proposal.block_start,to,pivot);
    proposal.block_s=combined.duration;
    proposal.elapsed=from.elapsed-from.block_s+combined.duration;
  }else{
    Plan transition;
    if(parent)transition.phases.push_back(from.edge.move);
    if(draft.spin)append_motion(r_,transition,*draft.spin);
    append_motion(r_,transition,draft.move);
    proposal.block_s=draft.move.duration;
    proposal.elapsed=from.elapsed+duration(transition)-(parent?from.edge.move.duration:0.);
  }
  // A discrete rest-to-rest estimate can overstate the duration of a
  // continuous merge. The final certificate enforces the strict task cap.
  if(proposal.elapsed>1.60*r_.task_duration_cap)return;
  auto& group=labels_[cell];
  auto duplicate=std::find_if(group.begin(),group.end(),[&](std::size_t id){
    return same_boundary(nodes_[id],proposal,count);
  });
  if(duplicate!=group.end() && nodes_[*duplicate].cost()<=proposal.cost()+1.e-9)return;
  constexpr std::size_t labels_per_cell=5;
  if(cell>=0 && duplicate==group.end() && group.size()>=labels_per_cell){
    duplicate=std::max_element(group.begin(),group.end(),[&](auto a,auto b){return nodes_[a].cost()<nodes_[b].cost();});
    if(nodes_[*duplicate].cost()<=proposal.cost())return;
  }
  ++checked;
  if(!clear(from,draft,end,to))return;
  ++swept;
  const auto index=nodes_.size();
  if(duplicate==group.end())group.push_back(index);
  else *duplicate=index;
  nodes_.push_back(std::move(proposal));
  const double speed=std::min(r_.limits.speed,r_.limits.cargo_center_speed>0.?r_.limits.cargo_center_speed:r_.limits.speed);
  const double heuristic=cell>=0?remaining_[cell]/speed:0.;
  queue_.emplace(nodes_[index].cost()+6.*heuristic,index);
}

void MotionSearch::rolling_turn(std::size_t index,int cell,Pose2d to) {
  const auto from=nodes_[index].endpoint.reference;
  const double angle=turn(from.yaw,to.yaw);
  if(std::abs(angle)<.04||std::abs(angle)>pi/2.+1.e-8||run_.stop())return;
  const double c=std::cos(angle),s=std::sin(angle),a=c-1.,den=a*a+s*s;
  const double dx=to.x-from.x,dy=to.y-from.y;
  // The two reference positions and the yaw change determine the common
  // instantaneous centre of rotation. Every mount has its own radius.
  const Point v0{(a*dx+s*dy)/den,(a*dy-s*dx)/den};
  const Point v1{c*v0.x-s*v0.y,s*v0.x+c*v0.y};
  double min_radius=std::numeric_limits<double>::infinity(),max_radius=0.;
  const double ch=std::cos(from.yaw),sh=std::sin(from.yaw);
  for(const auto& body:r_.vehicles){
    const double radius=std::hypot(v0.x+ch*body[0]-sh*body[1],v0.y+sh*body[0]+ch*body[1]);
    min_radius=std::min(min_radius,radius);
    max_radius=std::max(max_radius,radius);
  }
  const auto& l=r_.limits;
  if(min_radius<1.015*l.radius)return;
  auto axis=[](double from,double to,double entry,double exit,double entry_second,double exit_second){
    const double p1=from+entry/5.,p4=to-exit/5.;
    return Quintic{from,p1,2.*p1-from+entry_second/20.,2.*p4-to+exit_second/20.,p4,to};
  };
  Piece piece=stationary_piece(from);
  piece.x=axis(from.x,to.x,-angle*v0.y,-angle*v1.y,-angle*angle*v0.x,-angle*angle*v1.x);
  piece.y=axis(from.y,to.y,angle*v0.x,angle*v1.x,-angle*angle*v0.y,-angle*angle*v1.y);
  for(int k=1;k<=5;++k)piece.yaw[k]=from.yaw+angle*k/5.;
  Phase motion;
  motion.pieces.push_back(piece);
  double speed=l.speed;
  if(l.high_steer_speed>0.&&std::atan2(.5*l.wheelbase,min_radius-.5*l.track)>l.high_steer_angle)
    speed=std::min(speed,l.high_steer_speed);
  double rate=std::min({l.yaw_rate,speed/max_radius,l.wheel_speed/(max_radius+.5*std::hypot(l.wheelbase,l.track))});
  if(l.cargo_center_speed>0.){
    const auto& cargo=*r_.cargo;
    const double cargo_radius=std::hypot(v0.x+ch*cargo[0]-sh*cargo[1],v0.y+sh*cargo[0]+ch*cargo[1]);
    if(cargo_radius>0.)rate=std::min(rate,l.cargo_center_speed/cargo_radius);
  }
  double acceleration=l.acceleration/max_radius,jerk=l.jerk/max_radius;
  if(l.yaw_acceleration>0.)acceleration=std::min(acceleration,l.yaw_acceleration);
  if(l.yaw_jerk>0.)jerk=std::min(jerk,l.yaw_jerk);
  time_linear_phase(motion,std::abs(angle),rate,acceleration,jerk,l.min_motion_duration);
  add(index,cell,to,false,Mode::A,std::move(motion));
}

bool MotionSearch::finish(std::size_t index) {
  std::vector<const ActionLabel*> sequence;
  for(auto i=index;i;i=nodes_[i].parent)sequence.push_back(&nodes_[i]);
  std::vector<Phase> phases;
  for(auto i=sequence.rbegin();i!=sequence.rend();++i){
    const auto& next=**i;
    const auto& edge=next.edge;
    if(edge.spin)phases.push_back(*edge.spin);
    if(!edge.continuous){
      phases.push_back(edge.move);
      continue;
    }
    const auto end=next.endpoint.reference;
    auto motion=movement(next.block_start,end,edge.pivot,edge.move.mode);
    motion.gear=edge.move.gear;
    motion.heading0=motion.heading1=edge.move.heading0;
    timing(motion,next.block_start,end,edge.pivot);
    phases.back()=std::move(motion);
  }
  Plan plan;
  for(auto& move:phases)append_motion(r_,plan,std::move(move));
  const auto& end=nodes_[index].endpoint;
  const auto measured=body_headings(end,r_.vehicles.size());
  auto goal_heading=measured;
  bool align=false;
  for(std::size_t i=0;i<r_.vehicles.size();++i){
    if(r_.goal.constrain_heading[i])goal_heading[i]=r_.goal.heading[i];
    align|=std::abs(turn(measured[i],goal_heading[i]))>pi/180.;
  }
  if(align)append_motion(r_,plan,stationary_spin(r_,end,goal_heading));
  ++complete;
  if(!draft || duration(plan)<duration(*draft))draft=plan;
  return output_.submit(std::move(plan),run_,"ACTION_LATTICE",true);
}

void MotionSearch::search() {
  const auto from=r_.start.reference,to=r_.goal.reference;
  Sample initial;
  initial.reference=from;
  for(std::size_t i=0;i<r_.vehicles.size();++i)initial.bodies[i].pose.yaw=r_.start.heading[i];
  nodes_.push_back({-2,0,initial,{},from,0.,0.});
  auto moving=[&](auto source,int cell,Pose2d end){
    add(source,cell,end,false,Mode::A);
    add(source,cell,end,false,Mode::O);
  };
  if(std::abs(turn(from.yaw,to.yaw))<=1.e-8)moving(0,-1,to);
  else if(std::hypot(from.x-to.x,from.y-to.y)<6.*r_.limits.radius)rolling_turn(0,-1,to);
  while(!queue_.empty()&&!run_.stop()){
    if(finish(queue_.top().second))best_at_=1;
    queue_.pop();
  }
  if(!grid_.initialize())return;
  targets_=grid_.endpoints(to);
  const auto starts=grid_.endpoints(from);
  if(starts.empty()||targets_.empty())return;
  remaining_=remaining_cost(grid_,to,targets_,std::max(1.5,3.*max_radius_),run_);
  if(remaining_.empty())return;
  for(int id:starts)if(std::isfinite(remaining_[id]))moving(0,id,grid_.pose(id));
  const bool allow_pivot=grid_.can_pivot();
  while(!queue_.empty()&&!run_.stop()){
    const auto index=queue_.top().second;
    queue_.pop();
    const auto id=nodes_[index].cell;
    const auto& group=labels_.at(id);
    if(std::find(group.begin(),group.end(),index)==group.end())continue;
    if(id<0){
      if(finish(index) && !best_at_)best_at_=expanded+1;
      if(complete>=5)break;
      continue;
    }
    if(best_at_ && expanded>=best_at_+160)break;
    ++expanded;
    nearest=std::min(nearest,double(remaining_[id]));
    if(std::find(targets_.begin(),targets_.end(),id)!=targets_.end()){
      const auto p=nodes_[index].endpoint.reference;
      if(std::hypot(p.x-to.x,p.y-to.y)<1.e-7){
        if(finish(index)&&!best_at_)best_at_=expanded+1;
      }else moving(index,-1,to);
    }
    for(auto [dx,dy]:directions){
      int next=id;
      // Straight primitives can span several cells. Short expansions still
      // permit approaching a corner without assuming the long step fits.
      for(int length=1;length<=10;++length){
        next=grid_.translate(next,dx,dy);
        if(next<0 || !std::isfinite(remaining_[next]))break;
        if(length==1||length==4||length==10)moving(index,next,grid_.pose(next));
      }
    }
    // Visibility shortcuts come from already reachable physical states.
    // Preserve the actual boundary while stepping over grid staircases.
    const auto parent=nodes_[index].parent;
    if(parent && std::abs(turn(nodes_[parent].endpoint.reference.yaw,
                              nodes_[index].endpoint.reference.yaw))<1.e-8){
      for(auto [dx,dy]:directions){
        const int next=grid_.translate(id,dx,dy);
        if(next>=0 && remaining_[next]<remaining_[id])moving(parent,next,grid_.pose(next));
      }
    }
    if(allow_pivot)for(int dir:{-1,1}){
      const auto next=grid_.rotate(id,dir);
      if(next>=0 && std::isfinite(remaining_[next]))add(index,next,grid_.pose(next),true,Mode::A);
    }
    for(int dir:{-1,1}){
      const auto p=grid_.pose(id);
      const double rotation=turn(p.yaw,grid_.next_heading(id,dir));
      const double chord=(r_.limits.radius+1.20*max_radius_)*2.*std::sin(.5*std::abs(rotation));
      const double angle=nodes_[index].endpoint.bodies[0].pose.yaw+.5*rotation;
      const int dx=std::lround(chord*std::cos(angle)/grid_.spacing());
      const int dy=std::lround(chord*std::sin(angle)/grid_.spacing());
      if(!dx&&!dy)continue;
      for(int sign:{1,-1}){
        if(sign<0&&!r_.allow_reverse)continue;
        const int next=grid_.curved_target(id,sign*dx,sign*dy,dir);
        if(next>=0&&remaining_[next]<remaining_[id])rolling_turn(index,next,grid_.pose(next));
      }
    }
  }
}
} // namespace
void search_detail::plan_formation_actions(const Request& r,const std::vector<Box>& obstacles,
                                           const Run& run,ActionCandidates& candidates,Result& result){
  constexpr std::array levels{std::pair{4,.20},std::pair{16,.15},std::pair{72,.10}};
  for(std::size_t i=0;i<levels.size()&&!run.stop();++i){
    const auto [headings,spacing]=levels[i];
    const auto begin=Clock::now();
    const auto trial=run.until(begin+(run.end-begin)/static_cast<int>(levels.size()-i));
    const Cancel stopped=[&]{return trial.stop();};
    Lattice lattice(r,obstacles,headings,spacing,stopped);
    MotionSearch search(r,lattice,trial,candidates);
    search.search();
    const double elapsed=std::chrono::duration<double>(Clock::now()-begin).count();
    result.seed_seconds+=elapsed;
    result.trace.push_back("ACTION_LATTICE:"+std::to_string(headings)+
      ":EXPANDED="+std::to_string(search.expanded)+":CHECKED="+std::to_string(search.checked)+
      ":SWEPT="+std::to_string(search.swept)+":COMPLETE="+std::to_string(search.complete)+
      ":REMAIN="+std::to_string(search.nearest));
    if(search.draft)result.trace.push_back("ACTION_DRAFT_DURATION:"+std::to_string(duration(*search.draft)));
    if(search.draft && !run.stop()){
      const auto now=Clock::now();
      const auto polish=run.until(now+(run.end-now)/static_cast<int>(levels.size()-i));
      refine_formation_actions(r,obstacles,polish,result.plan?*result.plan:*search.draft,candidates);
    }
    if(result.plan)break;
  }
}
} // namespace fwis_hybrid_joint

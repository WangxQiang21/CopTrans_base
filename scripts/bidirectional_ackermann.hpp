#pragma once
// Supplementary single-vehicle experiment only. Identical arc model, task,
// phase representation, timing and certification as the production benchmark.
#include "ackermann_hybrid_astar.hpp"
#include <iostream>
#include <map>
#include <iomanip>

namespace fwis_hybrid_joint::benchmark {
namespace two_way {
using Point=fwis_planning_core::Point2d;
using Path=std::vector<Arc>;
using Heap=std::priority_queue<std::pair<double,int>,std::vector<std::pair<double,int>>,std::greater<>>;
constexpr double inf=std::numeric_limits<double>::infinity();
inline double delta(double a,double b){return std::remainder(b-a,2*pi);}
inline double dist(Pose2d p,Pose2d q){return std::hypot(p.x-q.x,p.y-q.y);}

// Lossless union of occupied runs with identical column intervals on adjacent rows.
struct World {
  struct Box {double x,y,a,b;};
  std::vector<Box> walls;
  Point origin;
  double right,top,a,b,corner,R;
  explicit World(const Request& r){
    auto& g=*r.grid;
    origin=g.origin();
    double dx=g.resolution();
    right=origin.x+g.width()*dx; top=origin.y+g.height()*dx;
    a=r.vehicles[0][2]*.5; b=r.vehicles[0][3]*.5;corner=std::hypot(a,b);
    R=r.limits.radius*1.001;
    std::map<std::pair<int,int>,int> active;
    for(int y=0;y<=int(g.height());++y){
      decltype(active) next;
      if(y<int(g.height()))for(int x=0;x<int(g.width());){
        if(!g.occupied(x,y)){++x;continue;}
        int start=x;
        do {++x;} while(x<int(g.width())&&g.occupied(x,y));
        auto k=std::make_pair(start,x);
        next[k]=active.count(k)?active.at(k):y;
      }
      for(auto [span,start]:active)if(!next.count(span)){
        auto [u,v]=span;
        walls.push_back({origin.x+(u+v)*.5*dx,origin.y+(start+y)*.5*dx,
                         (v-u)*.5*dx,(y-start)*.5*dx});
      }
      active.swap(next);
    }
  }
  // Separation along any one of the four SAT axes certifies a Euclidean
  // margin. Midpoint dilation bounds every point of the moving chassis.
  bool clear(Pose2d q,double pad=0.)const {
    double c=std::cos(q.yaw),s=std::sin(q.yaw),C=std::abs(c),S=std::abs(s);
    pad+=1e-9;
    double x=a*C+b*S+pad,y=a*S+b*C+pad;
    if(q.x-x<=origin.x||q.x+x>=right||q.y-y<=origin.y||q.y+y>=top)return false;
    for(const auto& w:walls){
      double u=w.x-q.x,v=w.y-q.y;
      if(std::abs(u)>x+w.a||std::abs(v)>y+w.b)continue;
      if(std::abs(c*u+s*v)<=a+pad+C*w.a+S*w.b&&
         std::abs(c*v-s*u)<=b+pad+S*w.a+C*w.b)return false;
    }
    return true;
  }
  bool sweep(Pose2d q,Arc e)const{
    Arc half{e.travel*.5,e.curvature};
    auto m=advance(q,half);
    const double pad=std::abs(half.travel)*(1.+corner*std::abs(e.curvature));
    if(clear(m,pad))return true;
    if(pad<.001||!clear(m))return false;
    return sweep(q,half)&&sweep(m,half);
  }
  bool valid(Pose2d q,const Path& path,Pose2d target)const{
    for(auto e:path){
      if(!sweep(q,e))return false;
      q=advance(q,e);
    }
    return dist(q,target)<1e-8&&std::abs(delta(q.yaw,target.yaw))<1e-8;
  }
};

// 2D soft-clearance guidance only. It never removes an SE(2) state.
struct Field {
  static constexpr double step=.045;
  int w,h;
  Point o;
  std::vector<double> cost;
  int index(Pose2d q)const{
    return std::clamp(int((q.x-o.x)/step),0,w-1)+w*std::clamp(int((q.y-o.y)/step),0,h-1);
  }
  Field(const World& m,Pose2d target):w(std::ceil((m.right-m.origin.x)/step)),
      h(std::ceil((m.top-m.origin.y)/step)),o(m.origin),cost(w*h,inf){
    std::vector<double> scale(w*h);
    for(int i=0;i<w*h;++i){
      double x=o.x+(i%w+.5)*step,y=o.y+(i/w+.5)*step;
      double clearance=1.;
      for(auto& z:m.walls){
        double dx=std::max(0.,std::abs(z.x-x)-z.a),dy=std::max(0.,std::abs(z.y-y)-z.b);
        clearance=std::min(clearance,dx*dx+dy*dy);
      }
      double d=std::sqrt(clearance);
      scale[i]=d<m.b-.02?inf:1.+2.5*std::max(0.,m.corner-d);
    }
    Heap wave;
    int root=index(target);
    wave.emplace(0.,root);cost[root]=0.;
    while(!wave.empty()){
      auto [d,k]=wave.top();wave.pop();
      if(cost[k]!=d)continue;
      for(int j=-1;j<=1;++j)for(int i=-1;i<=1;++i){
        int x=k%w+i,y=k/w+j;
        if(x<0||x>=w||y<0||y>=h)continue;
        int n=y*w+x;
        double value=d+(i*j?1.41421356237:1.)*step*scale[n];
        if(value<cost[n]){cost[n]=value;wave.emplace(value,n);}
      }
    }
  }
};

// Signed CSC tangents and CCC intersections. Each segment can use either
// gear. Re-integrate every shot to reject singular or inexact endpoints.
template<class Emit>
void shots(Pose2d p,Pose2d q,double R,Emit emit){
  for(int l:{1,-1})for(int r:{1,-1}){
    double dx=q.x-p.x+R*(l*std::sin(p.yaw)-r*std::sin(q.yaw));
    double dy=q.y-p.y+R*(r*std::cos(q.yaw)-l*std::cos(p.yaw));
    double d=std::hypot(dx,dy),offset=(r-l)*R;
    if(d<1e-10)continue;
    auto add=[&](double h1,double h2,Arc middle){
      Path path;
      for(auto e:{Arc{l*R*delta(p.yaw,h1),l/R},middle,Arc{r*R*delta(h2,q.yaw),r/R}})
        if(std::abs(e.travel)>1e-9)path.push_back(e);
      if(!path.empty())emit(path);
    };
    for(double sign:{1.,-1.}){
      if(d>=std::abs(offset)){
        double s=sign*std::sqrt(d*d-offset*offset);
        double h=std::atan2(dy,dx)-std::atan2(offset,s);
        add(h,h,{s,0.});
      }
      if(l==r&&d<=4.*R){
        double v=sign*std::sqrt(std::max(0.,4*R*R-.25*d*d))/d;
        double x=.5*dx-v*dy,y=.5*dy+v*dx;
        double h1=std::atan2(l*x,-l*y),h2=std::atan2(l*(x-dx),-l*(y-dy));
        add(h1,h2,{-l*R*delta(h1,h2),-l/R});
      }
    }
  }
}

struct Node {
  Pose2d pose;
  double cost;
  int parent;
  Arc arc;
};
struct Tree {
  static constexpr double bin=.028, tile=.38;
  static constexpr int angles=96;
  bool backwards;
  double radius;
  Pose2d target;
  Field field;
  std::vector<Node> nodes;
  std::unordered_map<std::uint64_t,int> label;
  std::map<std::pair<int,int>,std::vector<int>> near;
  Heap open;
  double closest=inf;
  Tree(const World& m,Pose2d p,Pose2d q,bool reverse):backwards(reverse),radius(m.R/1.001),target(q),field(m,q){
    nodes.push_back({p,0.,-1,{}});
    label[key(p,{})]=0;
    open.emplace(0.,0);
  }
  std::uint64_t key(Pose2d p,Arc arc)const{
    auto ix=std::llround((p.x-field.o.x)/bin),iy=std::llround((p.y-field.o.y)/bin);
    int yaw=(int(std::lround(p.yaw*angles/(2*pi)))+angles)%angles;
    // Distinct incoming steering and gear change the cost of the next edge.
    auto action=std::lround(2.*radius*arc.curvature)+2+(arc.travel<0.?5:0);
    return (((std::uint64_t(ix)<<32)+iy)*angles+yaw)*10+action;
  }
  double guide(Pose2d p)const{
    double g=field.cost[field.index(p)];
    if(!std::isfinite(g))g=dist(p,target)+5.;
    return std::max(g,radius*std::abs(delta(p.yaw,target.yaw)));
  }
  int pop(){
    while(!open.empty()){
      int i=open.top().second;open.pop();
      auto& n=nodes[i];
      if(label.at(key(n.pose,n.arc))!=i)continue;
      near[{int(std::floor(n.pose.x/tile)),int(std::floor(n.pose.y/tile))}].push_back(i);
      closest=std::min(closest,guide(n.pose));
      return i;
    }
    return -1;
  }
  void expand(const World& m,int id){
    Node n=nodes[id];
    for(double length:{.32,.16,.08})for(int gear:{1,-1})for(int turn:{0,2,-2,1,-1}){
      Arc e{gear*length,.5*turn/m.R};
      auto q=advance(n.pose,e);
      auto k=key(q,e);
      double cost=n.cost+length*((gear<0)!=backwards?1.1:1.);
      if(n.parent>=0){
        if(n.arc.travel*gear<0.)cost+=.42;
        if(n.arc.curvature!=e.curvature)cost+=.18;
      }
      auto it=label.find(k);
      if(it!=label.end()&&nodes[it->second].cost<=cost+1e-8)continue;
      if(!m.clear(q)||!m.sweep(n.pose,e))continue;
      int next=nodes.size();
      nodes.push_back({q,cost,id,e});
      label[k]=next;
      open.emplace(cost+5.*guide(q),next);
    }
  }
  std::vector<int> neighbors(Pose2d q)const{
    int x=std::floor(q.x/tile),y=std::floor(q.y/tile);
    std::vector<std::pair<double,int>> best;
    for(int i=x-2;i<=x+2;++i)for(int j=y-2;j<=y+2;++j){
      auto found=near.find({i,j});
      if(found==near.end())continue;
      for(int id:found->second){
        auto& n=nodes[id];
        double d=dist(n.pose,q);
        if(d>1.)continue;
        double angle=std::atan2(q.y-n.pose.y,q.x-n.pose.x);
        double merit=d+.42*std::abs(delta(n.pose.yaw,q.yaw))+
                   .55*std::abs(std::sin(angle-n.pose.yaw))+.045*n.cost;
        best.emplace_back(merit,id);
      }
    }
    std::size_t take=std::min<std::size_t>(8,best.size());
    std::partial_sort(best.begin(),best.begin()+take,best.end());
    std::vector<int> ids;
    for(std::size_t i=0;i<take;++i)ids.push_back(best[i].second);
    if(dist(nodes[0].pose,q)<2.8)ids.push_back(0);
    return ids;
  }
};

inline Path connect(const World& m,const Tree& a,int i,const Tree& b){
  const auto p=a.nodes[i].pose;
  double best=inf;
  Path bridge;
  int mate=-1;
  for(int j:b.neighbors(p)){
    auto q=b.nodes[j].pose;
    shots(p,q,m.R,[&](const Path& path){
      double cost=b.nodes[j].cost;
      Arc prev=a.nodes[i].arc;
      for(auto e:path){
        cost+=std::abs(e.travel)+(prev.travel*e.travel<0?.42:0.)+(prev.curvature!=e.curvature?.18:0.);
        prev=e;
      }
      if(prev.travel*b.nodes[j].arc.travel>0.)cost+=.42;
      if(cost<best&&m.valid(p,path,q)){best=cost;bridge=path;mate=j;}
    });
  }
  if(mate<0)return {};
  Path result;
  for(;i>0;i=a.nodes[i].parent)result.push_back(a.nodes[i].arc);
  std::reverse(result.begin(),result.end());
  result.insert(result.end(),bridge.begin(),bridge.end());
  for(int j=mate;j>0;j=b.nodes[j].parent){
    auto e=b.nodes[j].arc;
    result.push_back({-e.travel,e.curvature});
  }
  if(a.backwards){
    std::reverse(result.begin(),result.end());
    for(auto& e:result)e.travel=-e.travel;
  }
  return merge_constant_arcs(result);
}
// The input is one backtracked Hybrid A* route, never an AOS path. Shorten
// subpaths between the same continuous poses before time parametrization.
inline void seed_time(Phase& ph,Arc arc,const Limits& l){
  double k=std::abs(arc.curvature);
  double v=l.speed,a=l.acceleration,j=l.jerk;
  if(k>0.){
    v=std::min(v,l.yaw_rate/k);
    if(l.yaw_acceleration>0.)a=std::min(a,l.yaw_acceleration/k);
    if(l.yaw_jerk>0.)j=std::min(j,l.yaw_jerk/k);
  }
  search_detail::time_linear_phase(ph,std::abs(arc.travel),v,a,j,l.min_motion_duration);
}
inline double estimate(const Path& arcs,const Limits& l){
  double t=0.;
  double k=0.;
  bool first=true;
  Phase ph;
  for(auto e:arcs){
    double range=0.;
    for(double y:{-.5*l.track,.5*l.track}){
      auto angle=[&](double u){return std::atan2(.5*l.wheelbase*u,1.-y*u);};
      range=std::max(range,std::abs(angle(k)-angle(e.curvature)));
    }
    if(!first||range>1e-7||e.travel<0.)
      t+=l.prepare_time+.0001+std::max(1.875*range/l.steer_rate,std::sqrt(5.774*range/l.steer_acceleration));
    seed_time(ph,e,l);
    t+=ph.duration;
    first=false;k=e.curvature;
  }
  return t;
}
inline Path shorten(const World& m,const Request& r,const Path& arcs){
  std::vector<Pose2d> samples{r.start.reference};
  Path steps;
  for(auto e:arcs){
    int n=std::max(1,int(std::ceil(std::abs(e.travel)/.24)));
    e.travel/=n;
    for(int i=0;i<n;++i){
      samples.push_back(advance(samples.back(),e));
      steps.push_back(e);
    }
  }
  std::vector<Path> paths(samples.size());
  std::vector<double> costs(samples.size(),inf);
  costs.front()=0.;
  for(std::size_t j=1;j<samples.size();++j){
    auto update=[&](std::size_t i,const Path& edges,bool shortcut){
      double len=0.;
      for(auto e:edges)len+=std::abs(e.travel);
      if(costs[i]+len/r.limits.speed>=costs[j])return;
      if(shortcut&&!m.valid(samples[i],edges,samples[j]))return;
      Path p=paths[i];p.insert(p.end(),edges.begin(),edges.end());
      p=merge_constant_arcs(p);
      double score=estimate(p,r.limits);
      if(score+1e-7<costs[j]){paths[j]=std::move(p);costs[j]=score;}
    };
    update(j-1,{steps[j-1]},false);
    for(std::size_t i=0;i+1<j;++i){
      for(double factor:{1.,1.2,1.6,2.5,4.})
        shots(samples[i],samples[j],m.R*factor,[&](const Path& edges){update(i,edges,true);});
    }
  }
  if(costs.back()<estimate(arcs,r.limits)&&m.valid(r.start.reference,paths.back(),r.goal.reference))
    return paths.back();
  return arcs;
}
} // namespace two_way

inline AckermannResult bidirectional_a(const Request& r,Clock::time_point deadline){
  using namespace two_way;
  if(!r.allow_reverse||!r.grid||r.vehicles.size()!=1||r.cargo||r.limits.radius<=0.)
    throw std::invalid_argument("requires one reversible chassis");
  auto begin=Clock::now();
  auto elapsed=[](auto t){return std::chrono::duration<double>(Clock::now()-t).count();};
  if(r.vehicles[0][0]||r.vehicles[0][1])throw std::invalid_argument("expected a centered chassis");
  World m(r);
  Pose2d p=r.start.reference,q=r.goal.reference;
  if(!m.clear(p)||!m.clear(q))throw std::invalid_argument("blocked boundary pose");
  Tree f(m,p,q,false),b(m,q,p,true);
  AckermannResult out;
  out.timed.status="NO_CERTIFIED_SOLUTION_WITHIN_BUDGET";
  out.timed.reason="HYBRID_ASTAR_OPEN_EMPTY";
  for(int step=0;!f.open.empty()||!b.open.empty();++step){
    auto& a=step%2?b:f;
    int i=a.pop();
    if(i<0)continue;
    ++out.expansions;
    if(out.expansions%100000==0)
      std::cerr<<"expanded "<<out.expansions<<" distance "<<f.closest<<" "<<b.closest<<"\n";
    auto arcs=connect(m,a,i,step%2?f:b);
    if(!arcs.empty()){
      auto stage=Clock::now();
      std::cerr<<std::setprecision(17)<<"raw path";
      for(auto e:arcs)std::cerr<<" "<<e.travel<<","<<e.curvature;
      std::cerr<<"\n";
      arcs=shorten(m,r,arcs);
      out.arcs=arcs;
      out.geometry=arc_geometry(r,arcs,out.waypoints);
      for(std::size_t k=0;k<arcs.size();++k)seed_time(out.geometry.phases[k],arcs[k],r.limits);
      out.geometry_s+=elapsed(stage);
      stage=Clock::now();
      out.timed=retime_geometry(r,out.geometry,deadline);
      out.retime_s+=elapsed(stage);
      std::cerr<<"path "<<out.expansions<<" "<<arcs.size()<<" "<<out.timed.reason<<"\n";
      if(out.timed.plan){
        out.timed.first_certified_s=out.timed.first_policy_compliant_s=elapsed(begin);
        std::cerr<<"before_fit "<<duration(*out.timed.plan)<<"\n";
        auto smooth=Clock::now();
        auto refined=*out.timed.plan;
        search_detail::refine_passage_junctions(r,refined,{deadline,{}});
        if(duration(refined)<duration(*out.timed.plan)&&
           std::all_of(refined.phases.begin(),refined.phases.end(),[](const Phase& ph){return ph.mode==Mode::A;})&&
           certify(r,refined,deadline).executable)out.timed.plan=std::move(refined);
        out.geometry_s+=elapsed(smooth);
        std::cerr<<"refined "<<duration(*out.timed.plan)<<" "<<elapsed(smooth)<<"s\n";
        break;
      }
    }
    a.expand(m,i);
  }
  out.search_s=std::max(0.,elapsed(begin)-out.geometry_s-out.retime_s);
  return out;
}
} // namespace fwis_hybrid_joint::benchmark

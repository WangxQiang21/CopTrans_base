#include "action_search.hpp"
#include "clock.hpp"
#include "fwis_hybrid_joint/route.hpp"
#include "mtcg_sections.hpp"

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <numeric>

namespace fwis_hybrid_joint::mtcg {
namespace {
using Vec = Eigen::Vector3d;
using Pair = Eigen::Matrix<double, 2, 3>;
using search_detail::Run;
constexpr int samples_per_span = 12;

double distance(Pose2d a, Pose2d b) { return std::hypot(a.x-b.x,a.y-b.y); }

Pose2d cargo_center(const Request& r,Pose2d p) {
  const auto& f=*r.cargo;
  return {p.x+f[0]*std::cos(p.yaw)-f[1]*std::sin(p.yaw),
          p.y+f[0]*std::sin(p.yaw)+f[1]*std::cos(p.yaw),p.yaw};
}

// Local time density determines where to spend the cruise clock. The full
// interval certificate subsequently checks all bounds, including jerk.
double interval_time(const Request& r,Mode mode,const Sample& a,const Sample& b,double& necessary) {
  const auto& l=r.limits;
  double dt=l.cargo_center_speed>0.?
    distance(cargo_center(r,a.reference),cargo_center(r,b.reference))/l.cargo_center_speed:0.;
  necessary=dt;
  for(std::size_t i=0;i<r.vehicles.size();++i){
    const auto& p=a.bodies[i];const auto& q=b.bodies[i];
    const double ds=distance(p.pose,q.pose);
    necessary=std::max(necessary,ds/l.speed);
    dt=std::max(dt,ds/l.speed);
    if(mode==Mode::O){
      dt=std::max({dt,ds/l.wheel_speed,std::abs(q.oblique_angle-p.oblique_angle)/l.steer_rate});
      if(l.high_steer_speed>0. && std::max(std::abs(p.oblique_angle),std::abs(q.oblique_angle))>l.high_steer_angle)
        dt=std::max(dt,ds/l.high_steer_speed);
      continue;
    }
    const double angle=std::abs(search_detail::delta(p.pose.yaw,q.pose.yaw));
    necessary=std::max(necessary,angle/l.yaw_rate);
    dt=std::max({dt,angle/l.yaw_rate,std::sqrt(ds*angle/l.lateral_acceleration)});
    for(double side:{-.5*l.track,.5*l.track}){
      const double x0=1.-side*p.curvature,y0=.5*l.wheelbase*p.curvature;
      const double x1=1.-side*q.curvature,y1=.5*l.wheelbase*q.curvature;
      const double steer0=std::atan2(y0,x0),steer1=std::atan2(y1,x1);
      dt=std::max({dt,ds*std::max(std::hypot(x0,y0),std::hypot(x1,y1))/l.wheel_speed,
                   std::abs(steer1-steer0)/l.steer_rate});
      if(l.high_steer_speed>0. && std::max(std::abs(steer0),std::abs(steer1))>l.high_steer_angle)
        dt=std::max(dt,ds/l.high_steer_speed);
    }
  }
  return dt;
}

std::vector<double> cruise_times(const Request& r,const Phase& ph,const Run& run,double& old_clock_bound) {
  const int count=static_cast<int>(ph.pieces.size())*samples_per_span;
  std::vector<double> dt(count);
  std::array<double,cruise_ramps.size()+1> bound{},last_time{};
  auto prev=evaluate_geometry(r,ph,0.);
  double length=0.;
  for(int i=0;i<count;++i){
    if(run.stop())return {};
    const auto next=evaluate_geometry(r,ph,double(i+1)/count);
    double necessary=0.;
    dt[i]=interval_time(r,ph.mode,prev,next,necessary);
    // Chord length and net angle divided by their physical limits are
    // necessary durations, even when speed varies within this interval.
    for(std::size_t k=0;k<bound.size();++k){
      const double law=k<cruise_ramps.size()?cruise_ramps[k]:0.;
      const double t=hybrid_clock::inverse(double(i+1)/count,law);
      bound[k]=std::max(bound[k],necessary/(t-last_time[k]+1.e-11));
      last_time[k]=t;
    }
    if(!(dt[i]>0.) || !std::isfinite(dt[i]))return {};
    length+=distance(prev.reference,next.reference);prev=next;
  }
  old_clock_bound=*std::min_element(bound.begin(),bound.end());
  if(length<1.e-6)return {};
  const double v=r.limits.cargo_center_speed>0.?std::min(r.limits.speed,r.limits.cargo_center_speed):r.limits.speed;
  const double braking_samples=std::min(double(count),.5*v*v/r.limits.acceleration*count/length);
  const int look=std::max(1,int(std::round(.5*braking_samples)));
  const double sigma=std::max(1.,.65*braking_samples);
  const int radius=std::min(count,int(std::ceil(3.*sigma)));
  std::vector<double> envelope(count),kernel(radius+1),times(count+1,0.);
  for(int i=0;i<count;++i)
    envelope[i]=*std::max_element(dt.begin()+std::max(0,i-look),dt.begin()+std::min(count,i+look+1));
  for(int j=0;j<=radius;++j)kernel[j]=std::exp(-.5*j*j/(sigma*sigma));
  const double sum=2.*std::accumulate(kernel.begin(),kernel.end(),0.)-kernel[0];
  for(int i=0;i<count;++i){
    if(run.stop())return {};
    double density=0.;
    for(int j=-radius;j<=radius;++j)
      density+=kernel[std::abs(j)]*envelope[std::clamp(i+j,0,count-1)];
    times[i+1]=times[i]+density/sum;
    if(!std::isfinite(times[i+1]) || times[i+1]<=times[i])return {};
  }
  return times;
}

Vec control(const Piece& piece,int i) { return {piece.x[i],piece.y[i],piece.yaw[i]}; }

// Interpolate the inverse cumulative time by a monotone cubic. The harmonic
// endpoint slopes avoid angular jerk caused by slope jumps at sample points.
double station_at(const std::vector<double>& t,double at) {
  const int n=static_cast<int>(t.size())-1;
  const int i=std::clamp(int(std::upper_bound(t.begin(),t.end(),at)-t.begin())-1,0,n-1);
  const double h=t[i+1]-t[i],u=std::clamp((at-t[i])/h,0.,1.);
  const double left=i?h*2./(t[i+1]-t[i-1]):1.;
  const double right=i+1<n?h*2./(t[i+2]-t[i]):1.;
  return (i+u*(left+u*(3.-2.*left-right+u*(left+right-2.))))/n;
}

Pair endpoint(const Piece& p,bool end,double scale) {
  const Vec a=control(p,end?3:0),b=control(p,end?4:1),c=control(p,end?5:2);
  Pair jet;
  jet.row(0)=5.*scale*(end?c-b:b-a).transpose();
  jet.row(1)=20.*scale*scale*(c-2.*b+a).transpose();
  return jet;
}

// Quintic Hermite spans have two unknown derivatives at each interior knot.
// Matching the third and fourth derivatives gives a block tridiagonal system.
std::vector<Piece> interpolate(const std::vector<Vec>& p,const Pair& start,const Pair& end) {
  const int n=static_cast<int>(p.size())-1;
  std::vector<Pair> jet(n+1);
  std::vector<Eigen::Matrix2d> upper(n);
  Eigen::Matrix2d l,d,u;
  l<<7.,1.,-8.,-1.;d<<16.,0.,0.,6.;u<<7.,-1.,8.,-1.;
  jet.front()=start;jet.back()=end;
  for(int i=1;i<n;++i){
    Pair rhs;
    rhs.row(0)=15.*(p[i+1]-p[i-1]).transpose();
    rhs.row(1)=20.*(p[i+1]-2.*p[i]+p[i-1]).transpose();
    rhs-=l*jet[i-1];
    if(i==n-1)rhs-=u*end;
    const Eigen::Matrix2d inverse=(i==1?d:Eigen::Matrix2d(d-l*upper[i-1])).inverse();
    upper[i]=inverse*u;jet[i]=inverse*rhs;
  }
  for(int i=n-2;i>=1;--i)jet[i]-=upper[i]*jet[i+1];
  std::vector<Piece> pieces(n);
  for(int i=0;i<n;++i){
    auto& b=pieces[i];
    const std::array<Quintic*,3> axis{&b.x,&b.y,&b.yaw};
    for(int j=0;j<3;++j){
      const double a=p[i][j],z=p[i+1][j],da=jet[i](0,j)/5.,dz=jet[i+1](0,j)/5.;
      *axis[j]={a,a+da,a+2.*da+jet[i](1,j)/20.,z-2.*dz+jet[i+1](1,j)/20.,z-dz,z};
    }
  }
  return pieces;
}

Phase redistribute(const Request& r,const Phase& ph,const std::vector<double>& times) {
  const int n=std::max(8,int(std::ceil(1.5*ph.pieces.size())));
  const double step=times.back()/n;
  std::vector<Vec> p(n+1);
  for(int j=0;j<=n;++j){
    const auto state=evaluate_geometry(r,ph,station_at(times,step*j)).reference;
    p[j]={state.x,state.y,state.yaw};
  }
  // Copy the exact physical endpoints and preserve tangent and curvature.
  p.front()=control(ph.pieces.front(),0);p.back()=control(ph.pieces.back(),5);
  const auto first=endpoint(ph.pieces.front(),false,step/(samples_per_span*times[1]));
  const auto last=endpoint(ph.pieces.back(),true,
    step/(samples_per_span*(times.back()-times[times.size()-2])));
  Phase adjusted=ph;
  adjusted.pieces=interpolate(p,first,last);
  if(ph.mode==Mode::O)
    for(auto& piece:adjusted.pieces)piece.yaw.fill(ph.pieces.front().yaw.front());
  return adjusted;
}
} // namespace

void adjust_cruise_timing(const Request& r,Phase& ph,const Run& run,
                          std::size_t first_gate,std::size_t required_gate) {
  if(ph.pieces.size()<2 || run.stop())return;
  double old_clock_bound=0.;
  const auto times=cruise_times(r,ph,run,old_clock_bound);
  if(!times.empty()){
    auto adjusted=redistribute(r,ph,times);
    // This remains one selected path. Projecting its timing into the public
    // quintic format requires a new sweep and preservation of its gate visits.
    const bool gates_ok=required_gate==first_gate ||
      advance_route(r.ordered_reference_gates,first_gate,adjusted,run.end,run.cancel)>=required_gate;
    adjusted.cruise_ramp_fraction=cruise_ramps[2];
    if(gates_ok && search_detail::fit_action_clock(r,adjusted,run)){
      search_detail::polish_action_clock(r,adjusted,run);
      if(adjusted.duration>=old_clock_bound)search_detail::polish_action_clock(r,ph,run);
      if(adjusted.duration<ph.duration)ph=std::move(adjusted);
      return;
    }
  }
  search_detail::polish_action_clock(r,ph,run);
}
} // namespace fwis_hybrid_joint::mtcg

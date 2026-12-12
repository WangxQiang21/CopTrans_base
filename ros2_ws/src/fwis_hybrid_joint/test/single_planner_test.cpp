#include "fwis_hybrid_joint/single_planner.hpp"
#include "../src/single_lattice.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <set>

namespace {
namespace h = fwis_hybrid_joint;
namespace lat = h::lattice;
using namespace std::chrono_literals;
const h::Cancel running{};
auto deadline() { return h::Clock::now()+3s; }

h::Request scene(h::Pose2d start, h::Pose2d goal,
                 const std::function<bool(int,int)>& occupied = {}) {
  std::vector<std::uint8_t> cells(160*160);
  if (occupied) for (int y=0; y<160; ++y) for (int x=0; x<160; ++x)
    if (occupied(x,y)) cells[160*y+x]=100;
  h::Request r;
  r.grid=std::make_shared<h::GridSnapshot>(160,160,.05,lat::Point{},std::move(cells));
  r.vehicles={{0.,0.,.818,.580}};
  r.start.reference=start; r.start.heading[0]=start.yaw;
  r.goal.reference=goal; r.goal.heading[0]=goal.yaw;
  auto& l=r.limits;
  l.speed=1.5; l.acceleration=.42; l.jerk=1.3; l.high_steer_speed=.72;
  l.yaw_rate=l.spin_speed=.4; l.yaw_acceleration=l.spin_acceleration=.45;
  l.yaw_jerk=l.spin_jerk=1.;
  return r;
}

void verify(const h::Request& r,const h::Plan& plan,bool pure) {
  const auto proof=h::certify(r,plan,deadline());
  ASSERT_TRUE(proof.executable) << proof.reason;
  const auto end=h::evaluate(r,plan,h::duration(plan)).reference;
  EXPECT_LT(lat::dist(end,r.goal.reference),1.e-6);
  EXPECT_NEAR(lat::delta(end.yaw,r.goal.reference.yaw),0.,1.e-6);
  for (const auto& ph:plan.phases) if (ph.kind==h::Kind::Motion) {
    if (pure) {EXPECT_EQ(ph.mode,h::Mode::A);}
    for (int i=0;i<=20;++i) {
      const auto body=h::evaluate_phase(r,ph,ph.duration*i/20.).bodies[0];
      if (!i || i==20) {EXPECT_LT(std::hypot(body.vx,body.vy)+std::abs(body.wz),1.e-7);}
      if (ph.mode==h::Mode::A) {
        EXPECT_LE(std::abs(body.curvature),1./r.limits.radius+1.e-9);
        EXPECT_NEAR(body.wz,body.vx*body.curvature,1.e-8);
        EXPECT_NEAR(body.vy,0.,1.e-10);
        EXPECT_GE(body.vx*ph.gear[0],-1.e-10);
      } else if (ph.mode==h::Mode::O) {
        EXPECT_NEAR(lat::delta(body.pose.yaw,ph.heading0[0]),0.,1.e-9);
      } else {
        EXPECT_NEAR(std::hypot(body.vx,body.vy),0.,1.e-9);
      }
    }
  }
}

TEST(SinglePlanner, SignedArcsAndStraightLimit) {
  const h::Pose2d p{3.,3.,0.};
  for (double g:{1.,-1.}) {
    const lat::Arc arc{g*.6*lat::pi,1./1.2};
    const auto q=lat::advance(p,arc);
    EXPECT_NEAR(q.x,3.+1.2*g,1.e-12);
    EXPECT_NEAR(q.y,4.2,1.e-12);
    EXPECT_NEAR(q.yaw,g*.5*lat::pi,1.e-12);
    EXPECT_LT(lat::dist(lat::advance(q,{-arc.travel,arc.curvature}),p),1.e-12);
    EXPECT_DOUBLE_EQ(lat::advance(p,{g,0.}).x,3.+g);
    const auto r=scene(p,q);
    const auto result=h::solve_single(r,deadline(),{},true);
    ASSERT_TRUE(result.plan) << result.reason;
    verify(r,*result.plan,true);
  }
}

TEST(SinglePlanner, SignedAnalyticConnectionsReintegrateToSpecifiedPose) {
  const auto r=scene({3.,3.,.1},{4.,3.6,1.4});
  h::SingleStats stats;
  const lat::World world(r,{deadline(),running},stats);
  bool cusp=false;
  lat::shots(r.start.reference,r.goal.reference,world.R,[&](const lat::Path& path){
    if (!world.valid(r.start.reference,path,r.goal.reference)) return;
    for (std::size_t i=1;i<path.size();++i)
      if (path[i-1].travel*path[i].travel<0) cusp=true;
  });
  EXPECT_TRUE(cusp);
}

TEST(SinglePlanner, TreeLabelsSeparateGearAndCurvatureAndReverseTheGoalTree) {
  const h::Pose2d p{.8,3.,0.}, join{4.2,3.,0.};
  const auto q=lat::advance(join,{2.9,.2});
  const auto r=scene(p,q);
  h::SingleStats stats;
  const lat::World world(r,{deadline(),running},stats);
  std::vector<double> scale;
  lat::Tree f(world,p,q,false,scale), b(world,q,p,true,scale);
  std::set<std::uint64_t> keys;
  for (int g:{1,-1}) for (int turn=-2;turn<=2;++turn)
    keys.insert(f.key(p,{g*.16,.5*turn/world.R}));
  EXPECT_EQ(keys.size(),10u);
  // Put just one non-root node on each frontier. The last forward arc is
  // the goal-tree arc with travel negated, with its curvature unchanged.
  auto add=[](lat::Tree& t,h::Pose2d x,lat::Arc e){
    t.nodes.push_back({x,std::abs(e.travel),0,e});
    t.near[{int(x.x/t.tile),int(x.y/t.tile)}].push_back(1);
  };
  add(f,{3.5,3.,0.},{2.7,0.});
  add(b,join,{-2.9,.2});
  for (const auto& path:{lat::connect(world,f,1,b),lat::connect(world,b,1,f)}) {
    ASSERT_FALSE(path.empty());
    EXPECT_TRUE(world.valid(p,path,q));
    EXPECT_NEAR(path.back().travel,2.9,1.e-10);
    EXPECT_NEAR(path.back().curvature,.2,1.e-12);
  }
}

TEST(SinglePlanner, BackOutOfNarrowDeadEndOnlyWhenAllowed) {
  auto r=scene({6.04,4.,0.},{4.,4.,0.},[](int x,int y){return x>=130 || y<73 || y>=87;});
  for (bool pure:{true,false}) {
    const auto result=h::solve_single(r,deadline(),{},pure);
    ASSERT_TRUE(result.plan) << result.reason;
    verify(r,*result.plan,pure);
    EXPECT_TRUE(std::any_of(result.plan->phases.begin(),result.plan->phases.end(),[](const h::Phase& p){
      return p.kind==h::Kind::Motion && p.mode==h::Mode::A && p.gear[0]<0;
    }));
  }
  r.allow_reverse=false;
  EXPECT_FALSE(h::solve_single(r,deadline(),{},true).plan);
}

TEST(SinglePlanner, ForwardOnlyRightAngleKeepsContinuousHeading) {
  auto r=scene({3.,4.,0.},{4.,5.,lat::pi/2},[](int x,int y){
    return x>=91 || y<69 || (x<69 && y>=91); // 1.10 m L-shaped corridor
  });
  r.allow_reverse=false;
  const auto result=h::solve_single(r,deadline(),{},true);
  ASSERT_TRUE(result.plan) << result.reason;
  verify(r,*result.plan,true);
  for (const auto& ph:result.plan->phases) {
    if (ph.kind==h::Kind::Motion) {EXPECT_EQ(ph.gear[0],1);}
  }
  auto wrong=r;
  wrong.goal.reference.yaw=wrong.goal.heading[0]=0.;
  EXPECT_FALSE(h::certify(wrong,*result.plan,deadline()).executable);
}

TEST(SinglePlanner, ReversalRetainsStopPreparationAndNoSpin) {
  const h::Pose2d p{2.,3.,0.};
  const lat::Path path{{.9,0.},{-.75,-.65}};
  const auto r=scene(p,lat::advance(lat::advance(p,path[0]),path[1]));
  std::vector<h::Pose2d> poses;
  const auto result=h::retime_geometry(r,lat::arc_geometry(r,path,poses),deadline());
  ASSERT_TRUE(result.plan) << result.reason;
  verify(r,*result.plan,true);
  auto bad=*result.plan;
  const auto stop=std::find_if(bad.phases.begin(),bad.phases.end(),[](const h::Phase& p){
    return p.kind==h::Kind::Prepare && p.gear[0]<0;
  });
  ASSERT_NE(stop,bad.phases.end());
  EXPECT_GE(stop->duration,r.limits.prepare_time);
  bad.phases.erase(stop);
  EXPECT_FALSE(h::certify(r,bad,deadline()).executable);
}

TEST(SinglePlanner, SweepRejectsCornerHitEvenWithClearEndpointsAndCenterline) {
  const h::Pose2d p{2.,3.,0.}, q{6.,3.,0.};
  const auto free=scene(p,q);
  const auto blocked=scene(p,q,[](int x,int y){return x==80 && y==65;});
  h::SingleStats stats;
  const lat::World world(blocked,{deadline(),running},stats);
  ASSERT_TRUE(world.clear(p) && world.clear(q));
  EXPECT_FALSE(world.sweep(p,{4.,0.}));
  const auto result=h::solve_single(free,deadline(),{},true);
  ASSERT_TRUE(result.plan) << result.reason;
  verify(free,*result.plan,true);
  EXPECT_FALSE(h::certify(blocked,*result.plan,deadline()).executable);
  auto slow=free;
  slow.limits.wheel_speed=.02;
  EXPECT_FALSE(h::certify(slow,*result.plan,deadline()).executable);
}

TEST(SinglePlanner, NarrowCornerRejectsInteriorOfSpin) {
  const h::Pose2d p{4.,4.,0.}, q{4.,4.,lat::pi/2};
  const auto free=scene(p,q);
  const auto blocked=scene(p,q,[](int x,int y){return x==89 && y==80;});
  h::SingleStats stats;
  const lat::World world(blocked,{deadline(),running},stats);
  ASSERT_TRUE(world.clear(p) && world.clear(q));
  EXPECT_FALSE(world.clear({4.,4.,.6}));
  h::Sample start;
  start.reference=start.bodies[0].pose=p;
  const auto spin=h::search_detail::stationary_spin(free,start,h::uniform_vehicle_slots(q.yaw));
  const auto result=h::retime_geometry(free,{{spin}},deadline());
  ASSERT_TRUE(result.plan) << result.reason;
  verify(free,*result.plan,false);
  EXPECT_FALSE(h::certify(blocked,*result.plan,deadline()).executable);
}

TEST(SinglePlanner, TimeWindowIncludesObliqueDespiteCertifiedPureCandidate) {
  const auto r=scene({3.,3.,0.},{3.,4.,0.});
  h::SingleStats stats;
  const auto result=h::solve_single(r,deadline(),{},false,&stats);
  ASSERT_TRUE(result.plan) << result.reason;
  verify(r,*result.plan,false);
  EXPECT_GE(stats.feasible_candidates,2u);
  EXPECT_GT(stats.analytic_attempts,0u);
  EXPECT_EQ(std::count_if(stats.candidates.begin(),stats.candidates.end(),[](const auto& c){return c.selected;}),1);
  EXPECT_LE(h::duration(*result.plan),stats.minimum_s+std::max(.1,.01*stats.minimum_s));
  EXPECT_TRUE(std::any_of(result.plan->phases.begin(),result.plan->phases.end(),[](const h::Phase& p){
    return p.kind==h::Kind::Motion && p.mode==h::Mode::O;
  }));
}

TEST(SinglePlanner, CancellationAlsoDiscardsAnAlreadyCertifiedIncumbent) {
  const auto r=scene({3.,3.,0.},{5.,3.,0.});
  h::SingleStats stats;
  const auto result=h::solve_single(r,deadline(),[&]{return stats.feasible_candidates>0;},false,&stats);
  EXPECT_GT(stats.feasible_candidates,0u);
  EXPECT_EQ(result.status,"CANCELLED");
  EXPECT_FALSE(result.plan);
}

TEST(SinglePlanner, InvalidBlockedExpiredAndCancelledRequestsPublishNothing) {
  const auto r=scene({3.,3.,0.},{5.,3.,0.});
  const auto blocked=scene(r.start.reference,r.goal.reference,[](int x,int y){return x==60 && y==60;});
  for (bool pure:{true,false}) {
    EXPECT_FALSE(h::solve_single({},deadline(),{},pure).plan);
    EXPECT_FALSE(h::solve_single(blocked,deadline(),{},pure).plan);
    EXPECT_FALSE(h::solve_single(r,h::Clock::now(),{},pure).plan);
    int polls=0;
    const auto cancelled=h::solve_single(r,deadline(),[&]{return ++polls>=5;},pure);
    EXPECT_GE(polls,5);
    EXPECT_EQ(cancelled.status,"CANCELLED");
    EXPECT_FALSE(cancelled.plan);
  }
}
}  // namespace

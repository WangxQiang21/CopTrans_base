#include "fwis_hybrid_joint/model.hpp"
#include "../src/mtcg_sections.hpp"
#include "../src/action_search.hpp"
#include "fwis_hybrid_joint/route.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#ifdef COPTRANS_TEST_LINKED_IPOPT
extern "C" void casadi_load_nlpsol_ipopt();
class PluginEnvironment : public testing::Environment {
  void SetUp() override {casadi_load_nlpsol_ipopt();}
};
testing::Environment* const plugin_environment=testing::AddGlobalTestEnvironment(new PluginEnvironment);
#endif
namespace hj=fwis_hybrid_joint;
namespace {
hj::Request request(bool formation=false){
  hj::Request r;
  r.grid=std::make_shared<hj::GridSnapshot>(60,60,.25,fwis_planning_core::Point2d{-7.5,-7.5},std::vector<std::uint8_t>(3600));
  if(formation) {
    r.vehicles={{1,0,.838,.6},{0,1,.838,.6},{0,-1,.838,.6}};
    r.cargo=hj::Footprint{.50,0.,2.1,2.8};
  }else r.vehicles={{0,0,.818,.58}};
  r.start.reference={-2.5,0,0};r.goal.reference={2.5,.6,0};
  return r;
}
auto deadline(){return hj::Clock::now()+std::chrono::seconds(8);}
TEST(SinglePassage, RunsThroughASameGearJoinButStopsAtAReversal) {
  namespace search=hj::search_detail;
  const hj::Cancel cancel;
  for(auto [first,second]:{std::pair{1,1},std::pair{-1,-1},std::pair{1,-1}}){
    auto r=request();
    r.allow_reverse=true;
    r.start.reference={-2.*first,0.,0.};
    const hj::Pose2d seam{0.,0.,0.};
    r.goal.reference={second*1.5,0.,0.};
    hj::Plan plan;
    search::append_motion(r,plan,search::straight_motion(r,r.start.reference,seam,first));
    search::append_motion(r,plan,search::straight_motion(r,seam,r.goal.reference,second));
    ASSERT_TRUE(hj::certify(r,plan,deadline()).executable);
    const double before=hj::duration(plan);
    search::refine_passage_junctions(r,plan,{deadline(),cancel});
    ASSERT_TRUE(hj::certify(r,plan,deadline()).executable);
    int motions=0;
    for(const auto& p:plan.phases)if(p.kind==hj::Kind::Motion)++motions;
    EXPECT_LE(hj::duration(plan),before+1e-7);
    if(first==second){
      ASSERT_EQ(motions,1);
      const auto& cruise=plan.phases.back();
      double lo=0.,hi=cruise.duration;
      for(int i=0;i<40;++i){
        const double mid=(lo+hi)/2.;
        if(first*(hj::evaluate_phase(r,cruise,mid).reference.x-seam.x)<0.)lo=mid;else hi=mid;
      }
      EXPECT_GT(first*hj::evaluate_phase(r,cruise,hi).bodies[0].vx,.1);
    }else{
      EXPECT_EQ(motions,2);
      ASSERT_GE(plan.phases.size(),3u);
      EXPECT_EQ(plan.phases[plan.phases.size()-2].kind,hj::Kind::Prepare);
      EXPECT_EQ(plan.phases.back().gear[0],-1);
    }
  }
}
TEST(MtcgCruise, RedistributesMovingTimeWithOneCertifiedAckermannPhase) {
  auto r=request(true);
  r.start.reference={-5.,0.,0.};
  r.goal.reference={5.,0.,0.};
  r.ordered_reference_gates={{-.95,-.85,-.2,.2}};
  hj::Phase fixed;
  hj::Plan sections;
  // One spatial line with deliberately unequal increments of arc length.
  // A single uniform station rate is limited by the final spans.
  constexpr int spans=10;
  for(int k=0;k<spans;++k){
    const double s=double(k)/spans;
    hj::Piece p;
    for(int j=0;j<=5;++j){
      const double u=j/5.;
      p.x[j]=-5.+10.*(.1*s+.9*s*s+(.1+1.8*s)*u/spans+.9*j*(j-1)/(20.*spans*spans));
    }
    fixed.pieces.push_back(p);
    hj::Phase local;local.pieces={p};local.duration=5.;
    sections.phases.push_back(local);
  }
  fixed.duration=50.;
  hj::SeedGeometry geometry(r);
  const hj::Cancel cancel;
  const hj::search_detail::Run run{deadline(),cancel,&geometry};
  ASSERT_TRUE(hj::search_detail::fit_action_clock(r,fixed,run));
  hj::search_detail::polish_action_clock(r,fixed,run);
  const auto result=hj::mtcg::time_joint(r,sections,run.end,geometry);
  ASSERT_TRUE(result.plan)<<result.reason;
  EXPECT_TRUE(hj::certify(r,*result.plan,deadline()).executable);
  EXPECT_TRUE(hj::route_satisfied(r.ordered_reference_gates,*result.plan,deadline()));
  int motions=0;
  for(const auto& p:result.plan->phases)if(p.kind==hj::Kind::Motion){
    ++motions;
    EXPECT_EQ(p.mode,hj::Mode::A);
    EXPECT_LT(p.duration,.95*fixed.duration);
  }
  EXPECT_EQ(motions,1);
}
TEST(NativeSolver, CertifiedFormationTraversesASubcentimetreClearance) {
  auto r=request(true);
  r.cargo=hj::Footprint{0,0,.8,1.};
  r.vehicles={{.2,0.,.3,.18},{-.18,.23,.3,.18},{-.18,-.23,.3,.18}};
  std::vector<std::uint8_t> cells(600*201);
  for(int y=0;y<201;++y)if(y<50||y>=151)
    std::fill_n(cells.begin()+y*600,600,1);
  r.grid=std::make_shared<hj::GridSnapshot>(600,201,.01,fwis_planning_core::Point2d{-3.,-1.005},
                                             std::move(cells));
  r.start.reference={-2,0,0};r.goal.reference={2,0,0};
  const auto solution=hj::solve(r,deadline());
  ASSERT_TRUE(solution.plan)<<solution.reason;
  EXPECT_TRUE(hj::certify(r,*solution.plan,deadline()).executable);
  EXPECT_EQ("ACTION_LATTICE",solution.reason);
}
TEST(NativeSolver,RepeatedRequestsRebindEndpointsAndCanonicalInactiveGears){
  auto r=request();
  for(int i=0;i<3;++i){
    r.goal.reference.y=i*.5;
    auto result=hj::solve(r,deadline());ASSERT_TRUE(result.plan) << result.reason;
    auto audit=hj::certify(r,*result.plan,deadline());ASSERT_TRUE(audit.executable)<<audit.reason;
    auto end=hj::evaluate(r,*result.plan,hj::duration(*result.plan));
    EXPECT_NEAR(end.reference.y,r.goal.reference.y,1e-6);
    for(auto& p:result.plan->phases){EXPECT_EQ(1,p.gear[1]);EXPECT_EQ(1,p.gear[2]);}
  }
}
TEST(NativeSolver,OneSharedClockWithOppositeMountHeadings){
  auto r=request(true);r.start.heading[2]=r.goal.heading[2]=std::acos(-1.);
  hj::SolveOptions options;
  options.initial_sequence={hj::Mode::A};
  options.enable_edits=false;
  auto outcome=hj::solve(r,deadline(),{},options);ASSERT_TRUE(outcome.plan)<<outcome.reason;
  EXPECT_TRUE(hj::certify(r,*outcome.plan,deadline()).executable);
  for(auto& p:outcome.plan->phases)if(p.kind==hj::Kind::Motion){
    EXPECT_EQ(hj::Mode::A,p.mode); EXPECT_EQ(-1,p.gear[2]);EXPECT_EQ(1,p.gear[0]);
  }
}
TEST(NativeSolver, SolvesAndCertifiesTwoMountsWithAnExactCargoOutline) {
  auto r=request(true);
  r.vehicles={{-.85,0,.70,.42},{.85,0,.70,.42}};
  r.cargo=hj::Footprint{0.,0.,2.5,.6};
  r.cargo_polygon={{-1.25,-.3},{1.25,-.16},{1.25,.16},{-1.25,.3}};
  r.goal.reference={2.5,0.,0.};
  r.start.heading[1]=r.goal.heading[1]=std::acos(-1.);
  hj::SolveOptions options;
  int route_checks=0;
  options.accept_route=[&](const hj::Plan& plan,hj::Clock::time_point,const hj::Cancel&){
    ++route_checks;
    return hj::evaluate(r,plan,hj::duration(plan)).reference.x>2.49;
  };
  const auto result=hj::solve(r,deadline(),{},options);
  ASSERT_TRUE(result.plan)<<result.reason;
  EXPECT_GT(route_checks,0);
  const auto audit=hj::certify(r,*result.plan,deadline());
  EXPECT_TRUE(audit.executable)<<audit.reason;
  for(const auto& phase:result.plan->phases)if(phase.kind==hj::Kind::Motion){
    EXPECT_EQ(phase.mode,hj::Mode::A);
    EXPECT_TRUE(hj::same_vehicle_values(phase.gear,hj::Gears{1,-1},r.vehicles.size()));
  }
  const auto sample=hj::evaluate(r,*result.plan,hj::duration(*result.plan)/2.);
  EXPECT_NEAR(sample.bodies[1].pose.x-sample.bodies[0].pose.x,1.70,1e-10);
}
TEST(NativeSolver,ForwardOnlyObliqueHonorsEveryVehicleGear){
  hj::SolveOptions fixed;
  fixed.initial_sequence={hj::Mode::O};
  fixed.enable_edits=false;
  for(bool formation:{false,true}){
    auto r=request(formation);
    r.allow_reverse=false;
    r.goal.reference={r.start.reference.x+1.,0.,0.};
    // Only the last follower faces backwards in the formation counterexample.
    if(formation)r.start.heading[2]=r.goal.heading[2]=std::acos(-1.);
    else r.goal.reference.x=r.start.reference.x-1.;
    EXPECT_FALSE(hj::solve(r,deadline(),{},fixed).plan);
    r.goal.reference.x=r.start.reference.x+1.;
    r.start.heading.fill(0.);r.goal.heading.fill(0.);
    auto forward=hj::solve(r,deadline(),{},fixed);
    ASSERT_TRUE(forward.plan)<<forward.reason;
    for(const auto& phase:forward.plan->phases)
      EXPECT_TRUE(hj::same_vehicle_values(phase.gear,hj::uniform_vehicle_slots(1),r.vehicles.size()));
  }
}
TEST(NativeSolver,CancellationAndStationaryGoal){
  auto r=request();auto stopped=hj::solve(r,deadline(),[]{return true;});
  EXPECT_FALSE(stopped.plan);EXPECT_EQ("CANCELLED",stopped.status);
  EXPECT_EQ(0.,stopped.first_policy_compliant_s);
  r.goal=r.start;auto hold=hj::solve(r,deadline());ASSERT_TRUE(hold.plan)<<hold.reason;
  ASSERT_EQ(1u,hold.plan->phases.size());EXPECT_EQ(hj::Kind::Hold,hold.plan->phases.front().kind);
  EXPECT_EQ(hold.first_certified_s,hold.first_policy_compliant_s);
}
TEST(NativeSolver,TerminalAlignmentKeepsCargoStationaryAndRetainsSafeFallback){
  auto r=request(true);
  const auto yaw=std::acos(-1.)/2.;
  r.start.heading.fill(yaw);
  r.goal=r.start;
  r.goal.constrain_heading.fill(false);
  r.align_terminal_chassis=true;
  auto aligned=hj::solve(r,deadline());
  ASSERT_TRUE(aligned.plan)<<aligned.reason;
  ASSERT_EQ(aligned.terminal_alignment,"aligned");
  EXPECT_TRUE(hj::certify(r,*aligned.plan,deadline()).executable);
  const auto final=hj::evaluate(r,*aligned.plan,hj::duration(*aligned.plan));
  EXPECT_EQ(final.reference.x,r.start.reference.x);
  EXPECT_EQ(final.reference.y,r.start.reference.y);
  EXPECT_EQ(final.reference.yaw,r.start.reference.yaw);
  for(const auto& body:final.bodies) EXPECT_NEAR(body.pose.yaw,r.start.reference.yaw,1e-9);

  r.limits.steer_angle=.4;
  auto skipped=hj::solve(r,deadline());
  ASSERT_TRUE(skipped.plan)<<skipped.reason;
  EXPECT_EQ(skipped.terminal_alignment,"skipped_SPIN_WHEEL_ANGLE");
  ASSERT_EQ(skipped.plan->phases.size(),1u);
  EXPECT_EQ(skipped.plan->phases.front().kind,hj::Kind::Hold);
  EXPECT_TRUE(hj::certify(r,*skipped.plan,deadline()).executable);
}
TEST(NativeSolver,RecoversForwardAckermannAtTheLowSpeedCurvatureWitness){
  auto r=request(true);
  r.grid=std::make_shared<hj::GridSnapshot>(120,96,.25,fwis_planning_core::Point2d{0,0},
                                            std::vector<std::uint8_t>(120*96));
  r.start.reference={4.,5.6,0.};
  r.goal.reference={5.522379369389306,5.948435141765629,.45};
  r.goal.heading.fill(.45);r.goal.constrain_heading.fill(false);
  r.cargo=hj::Footprint{.5,0.,2.05,2.80};
  auto& limits=r.limits;
  limits.speed=.16;limits.acceleration=.22;limits.lateral_acceleration=.6;
  limits.yaw_rate=limits.spin_speed=.4;limits.yaw_acceleration=limits.spin_acceleration=.45;
  limits.yaw_jerk=3.;limits.wheel_speed=1.;
  hj::SolveOptions options;
  options.initial_sequence={hj::Mode::A};
  options.enable_edits=false;
  auto result=hj::solve(r,deadline(),{},options);ASSERT_TRUE(result.plan)<<result.reason;
  ASSERT_TRUE(hj::certify(r,*result.plan,deadline()).executable);
  for(const auto& phase:result.plan->phases)if(phase.kind==hj::Kind::Motion){
    EXPECT_EQ(phase.mode,hj::Mode::A);
    EXPECT_TRUE(hj::same_vehicle_values(phase.gear,hj::uniform_vehicle_slots(1),r.vehicles.size()));
  }
  EXPECT_GE(result.first_policy_compliant_s,result.first_certified_s);
}
TEST(NativeSolver,NearRankTerminalAngleAndNecessaryAuxiliaryTrackOriginalContract){
  auto r=request(true);
  r.goal.reference={2.5,0,0};
  r.goal.heading[1]=.004; // less than one degree of permissible terminal error
  auto a=hj::solve(r,deadline());
  ASSERT_TRUE(a.plan)<<a.reason;
  EXPECT_TRUE(hj::certify(r,*a.plan,deadline()).executable);
  for(const auto& p:a.plan->phases)if(p.kind==hj::Kind::Motion)EXPECT_EQ(hj::Mode::A,p.mode);

  // Full rank robust to the entire one-degree neighborhood. Three mounts
  // cannot leave this configuration in pure A, regardless of direction.
  r.start.heading=r.goal.heading={0.,.4,-.4};
  auto auxiliary=hj::solve(r,deadline());
  ASSERT_TRUE(auxiliary.plan)<<auxiliary.reason;
  EXPECT_TRUE(hj::certify(r,*auxiliary.plan,deadline()).executable);
  EXPECT_TRUE(std::any_of(auxiliary.plan->phases.begin(),auxiliary.plan->phases.end(),[](auto& p){
    return p.kind==hj::Kind::Motion && p.mode!=hj::Mode::A;}));
  EXPECT_GE(auxiliary.first_policy_compliant_s,auxiliary.first_certified_s);
  EXPECT_EQ(0u,auxiliary.reason.find("ACTION_LATTICE"));
}
TEST(NativeSolver,RefinesAnInteriorObstacleAtTheContinuousWitness){
  auto r=request();
  std::vector<std::uint8_t> cells(360*360);cells[65703]=1;
  r.grid=std::make_shared<hj::GridSnapshot>(360,360,.1,fwis_planning_core::Point2d{-18.,-18.},cells);
  r.start.reference={-4.246640372722037,-1.4787562534718381,.2904334947075935};
  r.goal.reference={2.5209852011970657,.5439851451322391,.29043349470759117};
  r.start.heading.fill(r.start.reference.yaw);r.goal.heading.fill(r.goal.reference.yaw);
  r.limits.speed=.6;r.limits.acceleration=.42;r.limits.jerk=1.3;
  r.limits.steer_rate=1.4;r.limits.steer_acceleration=2.8;
  hj::SolveOptions options;options.initial_sequence={hj::Mode::A};options.enable_edits=false;
  auto result=hj::solve(r,deadline(),{},options);
  ASSERT_TRUE(result.plan)<<result.reason;
  EXPECT_EQ(0.,result.edit_seconds);
  ASSERT_TRUE(hj::certify(r,*result.plan,deadline()).executable);
  auto found=[&](const std::string& part){
    return std::find_if(result.trace.begin(),result.trace.end(),[&](auto& line){return line.find(part)!=std::string::npos;});};
  auto collision=found("SEED:A:1:MAP_OBB_COLLISION"),refined=found("SEED:A:1:REFINE_WITNESS");
  ASSERT_NE(refined,result.trace.end());EXPECT_LT(collision,refined);EXPECT_LT(refined,found("SEED:A:1:CERTIFIED"));
}
TEST(NativeSolver,ObliqueChannelChangesDirectionWhileAllMountsKeepTheirHeading){
  for(bool formation:{false,true}){
    auto r=request(formation);
    std::vector<std::uint8_t> cells(60*60);
    for(int y=28;y<=31;++y)for(int x=29;x<=30;++x)cells[y*60+x]=1;
    r.grid=std::make_shared<hj::GridSnapshot>(60,60,.25,fwis_planning_core::Point2d{-7.5,-7.5},cells);
    r.start.reference={-5.,0.,0.};r.goal.reference={5.,0.,0.};
    hj::SolveOptions options;options.initial_sequence={hj::Mode::O};options.enable_edits=false;
    auto result=hj::solve(r,deadline(),{},options);
    ASSERT_TRUE(result.plan)<<result.reason;
    const auto audit=hj::certify(r,*result.plan,deadline());
    ASSERT_TRUE(audit.executable)<<audit.reason;
    ASSERT_EQ(result.plan->phases.size(),2u);
    EXPECT_EQ(result.plan->phases.front().kind,hj::Kind::Prepare);
    const auto& motion=result.plan->phases.back();
    EXPECT_EQ(motion.mode,hj::Mode::O);EXPECT_GT(motion.pieces.size(),1u);
    double min_angle=0.,max_angle=0.;
    for(int i=0;i<=160;++i){
      const auto sample=hj::evaluate_phase(r,motion,motion.duration*i/160.);
      EXPECT_NEAR(sample.reference.yaw,0.,1e-10);
      for(unsigned v=0;v<r.vehicles.size();++v){
        const auto& b=sample.bodies[v];
        EXPECT_DOUBLE_EQ(b.wz,0.);EXPECT_NEAR(b.pose.yaw,0.,1e-10);
        EXPECT_NEAR(b.pose.x-sample.reference.x,r.vehicles[v][0],1e-9);
        EXPECT_NEAR(b.pose.y-sample.reference.y,r.vehicles[v][1],1e-9);
        if(i==0 || i==160){EXPECT_NEAR(b.vx,0.,1e-12);EXPECT_NEAR(b.vy,0.,1e-12);}
        min_angle=std::min(min_angle,b.oblique_angle);max_angle=std::max(max_angle,b.oblique_angle);
      }
    }
    EXPECT_LT(min_angle,-.08);EXPECT_GT(max_angle,.08);
  }
}
TEST(NativeSolver,RemovesBlocksAfterAnActualMixedProposal){
  auto r=request();
  hj::SolveOptions options;options.initial_sequence={hj::Mode::A,hj::Mode::S,hj::Mode::O,hj::Mode::S,hj::Mode::A};
  auto result=hj::solve(r,deadline(),{},options);
  ASSERT_TRUE(result.plan)<<result.reason;
  ASSERT_TRUE(hj::certify(r,*result.plan,deadline()).executable);
  ASSERT_GE(result.attempts.size(),2u);
  EXPECT_EQ(0u,result.attempts.front().proposal.find("SEED:ASOSA"));
  EXPECT_NE(result.trace.end(),std::find(result.trace.begin(),result.trace.end(),"REPLACE_SUBSEQUENCE:A:1:CERTIFIED"));
}

TEST(NativeSolver,MovingMountsOnAFixedReferenceSeparateObliqueBlocks){
  auto r=request(true);
  hj::Piece line;line.x={0.,.2,.4,.6,.8,1.};line.y.fill(0.);line.yaw.fill(0.);
  hj::Phase crab;crab.mode=hj::Mode::O;crab.duration=10.;crab.pieces={line};
  hj::Piece turn;turn.x.fill(1.);turn.y.fill(0.);turn.yaw={0.,.1,.2,.3,.4,.5};
  hj::Phase pivot;pivot.mode=hj::Mode::A;pivot.duration=10.;pivot.pieces={turn};
  auto tail=crab;for(auto& x:tail.pieces[0].x)x+=1.;tail.pieces[0].yaw.fill(.5);
  const auto cost=hj::score_policy(r,{{crab,pivot,tail}},deadline());
  EXPECT_EQ(cost.auxiliary_blocks,2);
  EXPECT_NEAR(cost.oblique_length,2.,1e-10);
}

TEST(NativeSolver,ArchiveCostUsesAllMountsNormalizesBlocksAndMeasuresComfort){
  auto r=request(true);
  hj::Piece q;q.x.fill(0.);q.y.fill(0.);q.yaw.fill(0.);
  hj::Phase s;s.mode=hj::Mode::S;s.duration=8.;s.pieces={q};
  s.heading1={.2,-.3,.4};
  auto next=s;next.heading0=s.heading1;next.heading1={.3,-.4,.5};
  auto cost=hj::score_policy(r,{{s,next}},deadline());
  EXPECT_EQ(1,cost.auxiliary_blocks);
  EXPECT_NEAR(1.2,cost.spin_angle,1e-12);
  EXPECT_NEAR(.5+.25*1.2,cost.auxiliary_cost,1e-12);
  EXPECT_GT(cost.jerk_effort,0.);
  auto slow=s;slow.duration=16.;
  auto single=hj::score_policy(r,{{s}},deadline()),longer=hj::score_policy(r,{{slow}},deadline());
  EXPECT_LT(longer.jerk_effort,single.jerk_effort);EXPECT_TRUE(single.better_than(longer));

  auto one=request();q.x={0.,.2,.4,.6,.8,1.};hj::Phase drive;drive.duration=10.;drive.pieces={q};
  auto free_cost=hj::score_policy(one,{{drive}},deadline());
  auto near=one;std::vector<std::uint8_t> cells(60*60);
  // Wall starts at y=.50 m; the vehicle's half-width is .29 m. Move the
  // centerline 5 cm toward it so only the optional comfort envelope touches.
  for(int x=0;x<60;++x)cells[32*60+x]=1;
  near.grid=std::make_shared<hj::GridSnapshot>(60,60,.25,fwis_planning_core::Point2d{-7.5,-7.5},cells);
  drive.pieces[0].y.fill(.05);auto close_cost=hj::score_policy(near,{{drive}},deadline());
  EXPECT_NEAR(1.,close_cost.reference_length,1e-12);
  EXPECT_GT(close_cost.clearance_effort,free_cost.clearance_effort);EXPECT_TRUE(free_cost.better_than(close_cost));
  EXPECT_TRUE(free_cost.better_than(single));
}

}

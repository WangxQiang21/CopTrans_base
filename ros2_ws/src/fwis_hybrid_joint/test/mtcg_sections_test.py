import json
from pathlib import Path
import subprocess
import sys
import unittest

BINARY = sys.argv.pop(1)


def request(blocked=False):
    # A single cell intersects the cargo one quarter of the way through an
    # eight-metre section, away from all three prefilter placements.
    grid = dict(width=160, height=120, resolution=.1, origin=[-8., -6.],
                occupied_runs=[[60*160+59, 1]] if blocked else [])
    def boundary(x):
        return dict(reference=[x, 0., 0.], heading=[0., 0., 0.],
                    constrain_reference_yaw=True, constrain_heading=[True, True, False])
    limits = dict(radius=.9, speed=.5, acceleration=.45, jerk=2., lateral_acceleration=2.,
                  spin_speed=.55, spin_acceleration=.7, spin_jerk=3., yaw_rate=2.5,
                  yaw_acceleration=0., yaw_jerk=0., wheelbase=.494, track=.364, wheel_speed=3.,
                  steer_angle=1.5707963267948966, steer_rate=.8, steer_acceleration=1.5,
                  prepare_time=.7)
    return dict(grid=grid, cargo=[0., 0., 1.1, .5], vehicles=[[0., -.6, .4, .3], [0., .6, .4, .3]],
                start=boundary(-4.), goal=boundary(4.), limits=limits, allow_reverse=False,
                task_duration_cap=300.)


def run(r, xs, **options):
    msg = dict(operation="mtcg_sections", request=r, budget_s=6.,
               stations=[[x, 0., 0., 0., 0., 0.] for x in xs], **options)
    return json.loads(subprocess.check_output([BINARY], input=json.dumps(msg), text=True))


class SectionTest(unittest.TestCase):
    def test_fleet_vectors_use_the_request_count(self):
        r = request()
        r["vehicles"] = [[0., y, .4, .3] for y in [-1.2, -.6, 0., .6, 1.2]]
        for boundary in (r["start"], r["goal"]):
            boundary["heading"] = [0.] * len(r["vehicles"])
            boundary["constrain_heading"] = [True] * len(r["vehicles"])
        r["start"]["heading"][-1] = .2
        witness = run(r, [-4, 0, 4], probe=True, joint_portals=True)["witness"]
        self.assertEqual(witness["status"], "CERTIFIED_WITNESS")
        for phase in witness["plan"]:
            for field in ("gear", "heading0", "heading1"):
                self.assertEqual(len(phase[field]), len(r["vehicles"]))
        spin = next(p for p in witness["plan"] if p["kind"]=="motion" and p["mode"]=="S")
        self.assertAlmostEqual(spin["heading0"][-1], .2)
        self.assertAlmostEqual(spin["heading1"][-1], 0.)

    def test_obstacle_between_prefilter_samples(self):
        r = request(blocked=True)
        for prefilter in [False, True]:
            out = run(r, [-4, 4], prefilter=prefilter)
            self.assertEqual(out["status"], "ANALYZED")
            self.assertEqual(out["certified_ids"], [])
            self.assertGreater(out["swept"], 0)

    def test_spin_preserves_load_and_independent_headings(self):
        r = request()
        r["start"]["heading"] = [.18, -.22, 0.]
        out = run(r, [-4, 0, 4], boundaries=True)
        self.assertEqual(out["certified_ids"], run(r, [-4, 0, 4], prefilter=False)["certified_ids"])
        spin = next(edge for edge in out["relations"] if edge["mode"]=="S" and edge["from"]==0)
        self.assertEqual(spin["entry"]["reference"], spin["exit"]["reference"])
        self.assertEqual(spin["entry"]["heading"], [.18, -.22])

    def test_straight_cruise_uses_one_clock(self):
        r, xs = request(), [-4, -1, 2, 4]
        edges = run(r, xs, boundaries=True)["relations"]
        ids = [next(e["id"] for e in edges if e["mode"]=="A" and e["from"]==i and e["to"]==i+1)
               for i in range(len(xs)-1)]
        out = run(r, xs, witness_ids=ids)
        self.assertEqual(out["status"], "CERTIFIED_WITNESS")
        self.assertTrue(out["shared_cruise_clock"])
        self.assertLess(out["duration_s"], out["section_stop_duration_s"])
        self.assertEqual(len([p for p in out["plan"] if p["kind"]=="motion"]), 1)
        probe = run(r, xs, probe=True)
        self.assertTrue(probe["connected"])
        self.assertEqual(probe["witness"]["status"], "CERTIFIED_WITNESS")
        self.assertAlmostEqual(probe["witness"]["duration_s"], out["duration_s"])

    def test_two_sided_join_and_independent_certificate(self):
        r = request()
        r["start"]["heading"] = [.18, -.22, 0.]
        answer = run(r, [-4, -2, 0, 2, 4], probe=True, joint_portals=True)
        self.assertTrue(answer["connected"])
        self.assertTrue(0 <= answer["meeting"] < len(answer["sections"]))
        plan = answer["witness"]["plan"]
        self.assertEqual([p["mode"] for p in plan if p["kind"]=="motion"], ["S", "A"])
        proof = dict(operation="certify", request=r, budget_s=6., plan=plan)
        audit = json.loads(subprocess.check_output([BINARY], input=json.dumps(proof), text=True))
        self.assertTrue(audit["executable"])

    def test_solid_wall_separates_reachable_frontiers(self):
        r = request()
        r["grid"]["occupied_runs"] = [[i*160+79,2] for i in range(120)]
        answer = run(r, [-4, -2, 0, 2, 4], probe=True, joint_portals=True)
        self.assertFalse(answer["connected"])
        self.assertLess(answer["furthest"], answer["earliest"])
        self.assertNotIn("witness", answer)

    def test_gate_region_allows_straight_crossing_away_from_blocked_center(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from mtcg_planner import solve
        r = request()
        # Both rectangles contain the straight centreline. Their centres
        # contain obstacles one metre above it.
        r["ordered_reference_gates"] = [[-2.3,-1.1,-.3,2.5],[1.0,2.2,-.3,2.5]]
        r["grid"]["occupied_runs"] = [[71*160+63,1],[71*160+96,1]]
        out = solve(BINARY,r,{},6.)
        self.assertEqual(out["witness"]["status"],"CERTIFIED_WITNESS")
        plan = out["witness"]["plan"]
        self.assertEqual([p["mode"] for p in plan if p["kind"]=="motion"],["A"])
        self.assertLess(max(abs(y) for p in plan for piece in p["pieces"] for y in piece[1]),.5)
        proof = dict(operation="certify",request=r,budget_s=6.,plan=plan)
        self.assertTrue(json.loads(subprocess.check_output([BINARY],input=json.dumps(proof),
                                                          text=True))["executable"])

    def test_optional_terminal_alignment_obeys_fixed_headings(self):
        r = request()
        r["align_terminal_chassis"] = True
        r["goal"]["heading"][0] = .2
        out = run(r, [-4, 0, 4], probe=True)
        self.assertTrue(out["connected"])
        self.assertEqual(out["witness"]["status"], "CERTIFIED_WITNESS")
        self.assertEqual(out["witness"]["terminal_alignment"], "skipped_heading_constraint")


if __name__=="__main__":
    unittest.main()

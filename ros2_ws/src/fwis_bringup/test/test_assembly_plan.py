"""Application checks for temporal collision certification and native sampling."""

from math import atan2, pi
from types import SimpleNamespace

import numpy as np
import pytest

from fwis_bringup.assembly_plan import _schedule, pair_clearance, plan_assembly, sample_track, track_length


def straight(start, end, gear=1):
    yaw = atan2(gear * (end[1] - start[1]), gear * (end[0] - start[0]))
    pieces = [[a + (b - a) * i / 5 for i in range(6)] for a, b in zip(start, end)]
    pieces.append([yaw] * 6)
    phase = dict(mode="A", kind="motion", duration=4., heading0=[yaw] * 3, heading1=[yaw] * 3,
                 gear=[gear] * 3, pieces=[pieces])
    return dict(plan=[phase], delay_s=0., duration_s=phase["duration"], start=(*start, yaw), goal=(*end, yaw),
                request={"limits": {"speed": 1., "yaw_rate": .4, "spin_speed": .4}, "task_duration_cap": 20.})


def test_schedule_detects_between_endpoint_crossing_and_delays():
    first = straight((-1., 0.), (1., 0.))
    second = straight((0., -1.), (0., 1.))
    shape = (.50, .34)
    assert not pair_clearance(first, second, shape)["passed"]
    plan, _ = _schedule({1: first, 2: second}, shape)
    assert plan["duration_s"] > first["duration_s"]
    assert all(row["passed"] for row in plan["pair_checks"])


def test_vehicle_that_finished_is_still_an_obstacle():
    first = straight((-1., 0.), (0., 0.))
    second = dict(straight((0., -1.), (0., 0.)), delay_s=5.)
    report = pair_clearance(first, second, (.50, .34))
    assert not report["passed"]
    assert report["time_s"] > second["delay_s"]
    assert sample_track(first, 6.)["pose"] == first["goal"]


def test_speed_coordination_resolves_crossing_without_waiting_at_spawn():
    first = straight((-1., 0.), (1., 0.))
    second = straight((0., -1.), (0., 1.))
    third = straight((5., 5.), (9., 5.))
    third["duration_s"] = third["plan"][0]["duration"] = 8.
    shape = (.50, .34)
    assert not pair_clearance(first, second, shape)["passed"]
    schedule, _ = _schedule({1: first, 2: second, 3: third}, shape)
    assert schedule["duration_s"] == 8.
    assert schedule["delays"] == {1: 0., 2: 0., 3: 0.}
    assert schedule["motion_extensions_s"][2] > 0.
    assert schedule["tracks"][2]["plan"][0]["pieces"] == second["plan"][0]["pieces"]
    assert second["duration_s"] == 4.
    assert all(row["passed"] for row in schedule["pair_checks"])


def test_shorter_approach_leads_when_both_paths_cross():
    longer = dict(straight((-2., 0.), (2., 0.)), length_m=4.)
    nearer = dict(straight((0., -1.), (0., 1.)), length_m=2.)
    result, _ = _schedule({1: longer, 2: nearer}, (.50, .34))
    assert result["delays"][2] == 0.
    assert result["delays"][1] > 0.
    assert all(check["passed"] for check in result["pair_checks"])


def test_reverse_uses_physical_heading_and_signed_body_velocity():
    track = dict(straight((1., 0.), (-1., 0.), gear=-1), delay_s=2.)
    assert sample_track(track, 1.)["kind"] == "hold"
    assert sample_track(track, 4.)["pose"] == pytest.approx((0., 0., 0.))
    assert sample_track(track, 4.)["twist"][0] == pytest.approx(-.9375)
    assert sample_track(track, 6.)["twist"] == (0., 0., 0.)


def test_fixed_assignment_must_be_bijective():
    scene = SimpleNamespace(vehicle_ids=(1, 2, 3), offsets=((1., 0.), (0., 1.), (0., -1.)),
                            assembly_starts=((0., 0., 0.), (2., 0., pi), (2., 2., pi)))
    with pytest.raises(ValueError, match="different dock"):
        plan_assembly(scene, None, (5., 5., 0.), fixed={1: 1, 2: 1, 3: 2})


@pytest.mark.parametrize(
    ("strategy", "fixed", "expected_policy", "queries"),
    [("lazy", None, "euclidean_lazy", 3),
     ("full", None, "nearest_feasible_path_minimax", 9),
     ("lazy", {4: 3, 7: 1, 9: 2}, "specified", 3)],
)
def test_native_search_selects_and_certifies_docks(strategy, fixed, expected_policy, queries):
    starts = ((-3., 3., 0.), (-3., -3., 0.), (-3., 0., 0.))
    offsets = ((0., -3.), (0., 0.), (0., 3.))
    scene = SimpleNamespace(vehicle_ids=(4, 7, 9), offsets=offsets, assembly_starts=starts,
                            cargo=SimpleNamespace(offset=(.5, 0.)), vehicle_size=(.75, .52))
    grid = (dict(resolution=.1, origin=[-8., -8.]), np.zeros((160, 160), dtype=np.uint8))
    result = plan_assembly(scene, grid, (.5, 0., 0.), fixed=fixed, strategy=strategy)

    assert result["status"] == "passed", result["reason"]
    assert result["computation_backend"] == "cpp_native_search"
    assert result["assignment"] == {4: 3, 7: 1, 9: 2}
    assert result["assignment_policy"] == expected_policy
    assert result["dock_pair_queries"] == queries
    assert len(result["pair_checks"]) == 3
    assert all(check["passed"] for check in result["pair_checks"])
    for index, track in result["tracks"].items():
        offset = offsets[result["assignment"][index] - 1]
        assert track["request"]["goal"]["reference"] == (*offset, 0.)
        assert result["offsets"][index] == offset
        assert sample_track(track, result["duration_s"])["pose"] == pytest.approx((*offset, 0.))
        assert result["assignment_cost"]["distance_m"][index] == pytest.approx(track_length(track["plan"]))

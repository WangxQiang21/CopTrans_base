"""Invoke the installed transport solvers over the native request protocol."""

import json
import os
from pathlib import Path
import subprocess


def hybrid_call(operation, request, budget, *, solver=None, **fields):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        executable = (solver or Path(get_package_prefix("fwis_hybrid_joint")) /
                      "lib/fwis_hybrid_joint/hybrid_joint_case")
        message = json.dumps(dict(operation=operation, request=request, budget_s=budget, **fields),
                             allow_nan=False, separators=(",", ":"))
        result = subprocess.run([str(executable)], input=message + "\n", text=True, capture_output=True,
                                timeout=budget + 12., check=True,
                                env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"))
        return json.loads(result.stdout.splitlines()[-1])
    except (OSError, subprocess.SubprocessError, ValueError, IndexError, PackageNotFoundError) as error:
        return dict(status="native_unavailable", reason=str(error))


def solve_mtcg(request, options, budget):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix

    try:
        entry = Path(get_package_prefix("fwis_hybrid_joint")) / "lib/fwis_hybrid_joint/mtcg_plan"
        process = subprocess.run(
            [str(entry)], input=json.dumps(dict(request=request, options=options, budget_s=budget), allow_nan=False),
            text=True, capture_output=True, timeout=budget, check=True,
            env=dict(os.environ, OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1"))
        output = json.loads(process.stdout)
        witness = output.get("witness") or {}
    except (OSError, subprocess.SubprocessError, ValueError, PackageNotFoundError) as error:
        return dict(status="mtcg_error", reason=str(error))
    reason = output.get("reason") or ("MTCG_SECTION_DISCONNECTED" if output.get("connected") is False else output["status"])
    response = dict(witness, actual_backend="formation_mtcg_v5", reason=witness.get("reason", reason))
    if not witness:
        response["search"] = {key: output[key] for key in ("earliest", "furthest", "connected", "rejections") if key in output}
    if response.get("plan"):
        response["audit"] = hybrid_call("certify", request, 18., plan=response["plan"], options=options)
    return response


def solve_transport(request, options, budget, version, *, ackermann_only=False):
    if version in ("v3", "v4"):
        count = len(request["vehicles"])
        slots = 4 if count == 4 else 3
        solver = os.environ.get("COPTRANS_FOUR_SOLVER" if slots == 4 else "COPTRANS_BASELINE_SOLVER")
        if not solver:
            return dict(status="native_unavailable", reason="missing pinned transport solver")
        if count > slots:
            return dict(status="native_unavailable", reason="baseline supports up to four mounts")
        legacy_request = dict(request)
        for key in ("start", "goal"):
            pose = request[key]
            legacy_request[key] = dict(pose, heading=pose["heading"][:count] + [0.] * (slots - count),
                                       constrain_heading=pose["constrain_heading"][:count] + [False] * (slots - count))
        result = hybrid_call("solve", legacy_request, budget, solver=solver, options=options)
        result["actual_backend"] = {"v3": "formation_pps_v3", "v4": "formation_jmps_v4"}[version]
        return result
    if version == "v5" and not ackermann_only:
        return solve_mtcg(request, options, budget)
    return hybrid_call("solve", request, budget, options=options)

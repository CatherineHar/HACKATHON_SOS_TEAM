"""Charging counterpart of run_v2.py.

For every case in ``benchmarks_charging/cases`` it:

1. evaluates the Python ``greedy_charging`` baseline;
2. runs ``solver_charging.exe <case> <solution> [objective]``;
3. evaluates the produced solution with the reference evaluator
   (``evaluate_charging``, which also checks the explicit ``edge_ids``);
4. writes per-case metrics to ``results/charging_comparison.csv`` (same columns
   as ``results/v2_comparison.csv``) and stores the solutions in
   ``results/charging/`` (ready for the visualizer).

The workspace path may contain non-ASCII characters, so the solver is invoked
with ASCII-only *relative* paths.

Run:
    python run_charging.py                       # objective=pareto (default)
    python run_charging.py --objective makespan
    python run_charging.py --filter night
"""

import argparse
import csv
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
BENCH_DIR = ROOT / "benchmarks_charging"
V2_DIR = ROOT / "benchmarks_v2"
for d in (BENCH_DIR, V2_DIR):
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))

from benchmark import read_json  # noqa: E402
from charging_benchmark import evaluate_charging  # noqa: E402
from charging_solver import greedy_charging  # noqa: E402

SOLVER_BIN = ROOT / ("solver_charging.exe" if (ROOT / "solver_charging.exe").exists() else "solver_charging")
CASES_DIR = BENCH_DIR / "cases"
RESULTS_DIR = ROOT / "results"
SOLUTIONS_DIR = RESULTS_DIR / "charging"
OUT_CSV = RESULTS_DIR / "charging_comparison.csv"


def main():
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--objective", default="pareto",
                        choices=["pareto", "nowait", "distance", "makespan", "balanced"],
                        help="Optimisation objective passed to the solver (default: pareto)")
    parser.add_argument("--filter", default="", help="Only cases whose id contains this substring")
    parser.add_argument("--limit", type=int, default=0, help="Max number of cases (0 = all)")
    args = parser.parse_args()

    if not SOLVER_BIN.exists():
        print(f"Solver binary not found: {SOLVER_BIN}. Build it first:\n"
              f"  g++ -O2 -std=c++17 -o solver_charging.exe solver_charging.cpp", file=sys.stderr)
        return 1

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    SOLUTIONS_DIR.mkdir(parents=True, exist_ok=True)
    paths = sorted(CASES_DIR.glob("*.json"))
    if args.filter:
        paths = [p for p in paths if args.filter in p.name]
    if args.limit:
        paths = paths[:args.limit]
    if not paths:
        print(f"No json cases found in {CASES_DIR}", file=sys.stderr)
        return 1

    stats = {"easy": [], "medium": [], "hard": [], "edge": []}
    rows = []

    for p in paths:
        case = read_json(p)
        g_res = evaluate_charging(case, greedy_charging(case))

        sol_path = SOLUTIONS_DIR / f"{p.stem}.solution.json"
        case_rel = p.relative_to(ROOT)
        sol_rel = sol_path.relative_to(ROOT)
        t0 = time.perf_counter()
        proc = subprocess.run(
            [str(SOLVER_BIN), str(case_rel), str(sol_rel), args.objective],
            cwd=str(ROOT), capture_output=True, text=True,
        )
        ms = (time.perf_counter() - t0) * 1000.0
        if proc.returncode != 0:
            print(f"[FAIL] {case.get('id', p.stem)}: {proc.stderr.strip()}", file=sys.stderr)
            continue

        match = re.search(r"reroutes=(\d+)", proc.stderr)
        solver_reroutes = int(match.group(1)) if match else 0

        cpp_res = evaluate_charging(case, read_json(sol_path))
        diff = case["difficulty"]
        stats.setdefault(diff, []).append((
            cpp_res["complete"],
            g_res["distance_km"], cpp_res["distance_km"],
            g_res["makespan_minutes"], cpp_res["makespan_minutes"],
            ms,
        ))
        rows.append({
            "case_id": case["id"],
            "difficulty": diff,
            "period": case["period"],
            "complete": cpp_res["complete"],
            "unmet_target": cpp_res["unmet_target"],
            "greedy_km": round(g_res["distance_km"], 2),
            "cpp_km": round(cpp_res["distance_km"], 2),
            "greedy_makespan": round(g_res["makespan_minutes"], 2),
            "cpp_makespan": round(cpp_res["makespan_minutes"], 2),
            "solver_reroutes": solver_reroutes,
            "runtime_ms": round(ms, 2),
        })

    if not rows:
        print("No rows produced.", file=sys.stderr)
        return 1

    with OUT_CSV.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"\n=== Summary over {len(rows)} cases (benchmarks_charging, objective={args.objective}) ===")
    for diff, items in stats.items():
        if not items:
            continue
        comp_rate = sum(1 for x in items if x[0]) / len(items) * 100.0
        g_km = sum(x[1] for x in items) / len(items)
        c_km = sum(x[2] for x in items) / len(items)
        g_mk = sum(x[3] for x in items) / len(items)
        c_mk = sum(x[4] for x in items) / len(items)
        avg_ms = sum(x[5] for x in items) / len(items)
        km_pct = (c_km - g_km) / g_km * 100.0 if g_km > 0 else 0.0
        mk_pct = (c_mk - g_mk) / g_mk * 100.0 if g_mk > 0 else 0.0
        print(
            f"[{diff.upper():6s}] N={len(items):3d} | Complete: {comp_rate:5.1f}% | "
            f"Dist: {g_km:6.2f} -> {c_km:6.2f} km ({km_pct:+5.1f}%) | "
            f"Makespan: {g_mk:6.2f} -> {c_mk:6.2f} min ({mk_pct:+5.1f}%) | "
            f"Avg: {avg_ms:7.1f} ms"
        )
    print(f"\nCSV: {OUT_CSV}")
    print(f"Solutions: {SOLUTIONS_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

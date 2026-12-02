import csv
import importlib.util
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
BENCH_DIR = ROOT / "benchmarks_v2"
BENCH_FILE = BENCH_DIR / "benchmark.py"

spec = importlib.util.spec_from_file_location("benchmark_v2_module", str(BENCH_FILE))
if spec is None or spec.loader is None:
    raise RuntimeError(f"Cannot load benchmark module from {BENCH_FILE}")
bench_mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bench_mod)

evaluate = bench_mod.evaluate
greedy = bench_mod.greedy
read_json = bench_mod.read_json

SOLVER_BIN = ROOT / ("solver_v2.exe" if (ROOT / "solver_v2.exe").exists() else "solver_v2")
CASES_DIR = BENCH_DIR / "cases"
RESULTS_DIR = ROOT / "results"
SOLUTIONS_DIR = RESULTS_DIR / "solutions"
OUT_CSV = RESULTS_DIR / "v2_comparison.csv"


def main():
    if not SOLVER_BIN.exists():
        print(f"Solver binary not found: {SOLVER_BIN}", file=sys.stderr)
        return 1

    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    SOLUTIONS_DIR.mkdir(parents=True, exist_ok=True)
    paths = sorted(CASES_DIR.glob("*.json"))
    if not paths:
        print(f"No json cases found in {CASES_DIR}", file=sys.stderr)
        return 1

    stats = {"easy": [], "medium": [], "hard": [], "edge": []}
    rows = []

    for p in paths:
        case = read_json(p)
        g_res = evaluate(case, greedy(case))

        sol_path = SOLUTIONS_DIR / p.name
        t0 = time.perf_counter()
        subprocess.run([str(SOLVER_BIN), str(p), str(sol_path)], check=True)
        ms = (time.perf_counter() - t0) * 1000.0

        reroute_path = sol_path.with_name(sol_path.stem + ".reroutes.json")
        solver_reroutes = 0
        if reroute_path.exists():
            try:
                solver_reroutes = len(read_json(reroute_path).get("reroutes", []))
            except Exception:
                solver_reroutes = 0

        cpp_res = evaluate(case, read_json(sol_path))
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

    with OUT_CSV.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    print(f"\n=== Summary over {len(paths)} cases (benchmarks_v2) ===")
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
            f"Avg: {avg_ms:5.2f} ms"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

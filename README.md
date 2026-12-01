<div align="center">
  <img src="./photo.png" alt="Team on an E-Scooter" width="600"/>
</div>

# Scooter Rebalancing Solver

A high-performance C++ solver for dynamic electric scooter rebalancing on a weighted road graph with time-dependent road closures (`benchmarks-v2`).

The solver generates complete van routes with explicit road edge sequences (`edge_ids`), satisfying all station target inventory levels, respecting vehicle capacity constraints, and proactively routing around road closures before the deadline.

---

## Benchmark Results (`benchmarks_v2`, 1,000 Scenarios)

All solutions are evaluated using the official `benchmarks_v2/benchmark.py evaluate` script in full-route mode with explicit `edge_ids` on every leg (zero evaluator-assisted rerouting). The built-in `greedy` heuristic from `benchmark.py` serves as the feasible baseline.

| Difficulty | Cases | Completion Rate (`complete`) | Distance: `greedy` → Our C++ | Makespan: `greedy` → Our C++ | Avg Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Easy** | 331 | **100.0%** | 18.39 km → **10.46 km** (**−43.1%**) | 24.99 min → **16.47 min** (**−34.1%**) | 14.59 ms |
| **Medium** | 330 | **100.0%** | 71.80 km → **30.69 km** (**−57.3%**) | 61.83 min → **34.35 min** (**−44.4%**) | 28.48 ms |
| **Hard** | 330 | **100.0%** | 216.46 km → **71.80 km** (**−66.8%**) | 112.10 min → **57.36 min** (**−48.8%**) | 54.44 ms |
| **Edge** | 9 | **100.0%** | 2.96 km → **2.96 km** (0.0%) | 5.33 min → **5.33 min** (0.0%) | 12.49 ms |
| **Total** | **1,000** | **100.0%** | **101.29 km → 37.30 km (−63.2%)** | **65.76 min → 35.78 min (−45.6%)** | **32.31 ms** |

### Key Highlights
* **100% Feasibility:** Across all 1,000 scenarios, `complete: true`, `unmet_target: 0`, every van finishes empty, and all arrivals occur within `deadline_minutes`.
* **Closure-Aware Routing:** On scenarios with scheduled road closures (`events`), the router pre-computes valid detours at the `edge_ids` level (`reroute_count: 0`).
* **Sub-60 ms Execution:** Even on large graphs (`Hard`, 64 nodes and 224 directed edges), solving completes in ~54 ms on average.

---

## Solver Architecture (`solver_v2.cpp`)

1. **Zero-Dependency Flat JSON Parser (`JStore` / `JReader`):**
   * Stores JSON values, arrays, and object fields in contiguous flat vectors without recursive structural copies.
   * Uses standard C file I/O (`stdio`) for reliable cross-platform execution on Windows (MinGW64) and Linux.
2. **Time-Dependent A\* Router (`time_dependent_astar`):**
   * Computes minimum-time paths on a directed road graph using period-specific travel times (`morning`, `daytime`, `evening`, `night`) and dynamic edge closure timestamps (`close_at`).
   * Incorporates a Euclidean speed heuristic when node coordinates (`x_km`, `y_km`) are present and outputs exact `edge_ids` sequences.
3. **Multi-Stop Capacity-Aware Planner + Fallback (`solve_case_v2`):**
   * **Primary Stage (`solve_multistop`):** Tracks remaining van capacity (`capacity = 10`) to batch multiple surplus pickups and deficit drop-offs along a single tour, eliminating redundant shuttle trips.
   * **Fallback Stage (`solve_pairwise`):** Automatically falls back to safe `pickup -> drop` pair scheduling under tight deadline constraints.

---

## Project Structure

```text
HACKATHON/
├── benchmarks_v2/
│   ├── cases/                  # 1,000 input scenario JSON files
│   ├── reference/              # Reference solutions for edge cases
│   ├── benchmark.py            # Official evaluator and greedy baseline
│   └── manifest.json           # Dataset manifest
├── results/
│   ├── solutions/              # Generated solution JSON files per case
│   └── v2_comparison.csv       # Detailed metrics across all 1,000 cases
├── solver_v2.cpp               # C++ solver source code
├── solver_v2.exe               # Compiled executable
├── run_v2.py                   # Batch evaluation and comparison runner
├── vizualizator.html           # Interactive web route visualizer
└── README.md                   # Project documentation
```
## Build and Run
1. Compile the C++ Solver
Bash

g++ -O2 -std=c++17 -static solver_v2.cpp -o solver_v2.exe

2. Solve and Evaluate a Single Case
Bash

mkdir -p results
./solver_v2.exe benchmarks_v2/cases/edge_closure_detour.json results/sol.json
python benchmarks_v2/benchmark.py evaluate benchmarks_v2/cases/edge_closure_detour.json results/sol.json

3. Run All 1,000 Scenarios
Bash

python run_v2.py

This writes per-case metrics to results/v2_comparison.csv, saves individual solution JSON files to results/solutions/, and prints the summary table.
Route Visualization (vizualizator.html)

    Open vizualizator.html in any modern web browser.

    In the 1 · Benchmark input panel, load:

        📂 Case JSON — a scenario file from benchmarks_v2/cases/ (e.g., hard_morning_s11.json);

        🚚 Solution JSON — the corresponding output file from results/solutions/.

    Click ▶ Start to animate van trajectories, scooter pickups/drop-offs, and road-closure detours.

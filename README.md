```markdown
<div align="center">
  <img src="./photo.png" alt="Team on an E-Scooter" width="600"/>
</div>

# Scooter Rebalancing Solver

A high-performance C++ solver for dynamic electric scooter rebalancing on a weighted road graph with time-dependent road closures (`benchmarks-v2`) and an advanced battery-charging extension (`benchmarks-charging`).

The solver generates complete van routes with explicit road edge sequences (`edge_ids`) and online reroute logs (`*.reroutes.json`), satisfying all station target inventory levels, respecting vehicle capacity constraints, and promptly re-planning routes around road closures before the deadline.

---

## Team & Contributions (`SOS Team`)

| Team Members | Role & Contributions |
| :--- | :--- |
| **Ekaterina Kharamanian & Sofia Chanpalova** | **Base Solver (`solver_v2.cpp`):** Time-Dependent A\* routing, multi-stop capacity-aware planner, online dynamic re-planning & detour logging |
| **Alexander Sergeev & Kamilla Salimova** | **Advanced Charging Solver (`solver_charging.cpp`):** Battery & charging depot model, multi-seed planners (`immediate`, `deferred`, `nowait`), Tabu Search optimization |
| **Veronika Drozd** | **Interactive Visualizer (`vizualizator.html`):** HTML5 Canvas map engine, Base & Advanced Charging modes, real-time animation & interactive road blocking |
| **Evgeniia Zakharova** | **Presentation & Analysis:** Benchmark results analysis, `greedy` vs. C++ statistical evaluation, slide deck & defense structure |

---

## Benchmark Results

### 1. Base Suite (`benchmarks_v2`, 1,000 Scenarios)

All solutions are evaluated using the official `benchmarks_v2/benchmark.py evaluate` script in full-route mode with explicit `edge_ids` on every leg. The built-in `greedy` heuristic from `benchmark.py` serves as the feasible baseline.

| Difficulty | Cases | Completion Rate (`complete`) | Distance: `greedy` → Our C++ | Makespan: `greedy` → Our C++ | Avg Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Easy** | 331 | **100.0%** | 18.39 km → **10.49 km** (**−42.9%**) | 24.99 min → **16.51 min** (**−33.9%**) | 10.71 ms |
| **Medium** | 330 | **100.0%** | 71.80 km → **30.70 km** (**−57.3%**) | 61.83 min → **34.35 min** (**−44.4%**) | 10.89 ms |
| **Hard** | 330 | **100.0%** | 216.46 km → **71.82 km** (**−66.8%**) | 112.10 min → **57.37 min** (**−48.8%**) | 27.53 ms |
| **Edge** | 9 | **100.0%** | 2.96 km → **2.96 km** (0.0%) | 5.33 min → **5.33 min** (0.0%) | 9.41 ms |
| **Total** | **1,000** | **100.0%** | **101.24 km → 37.33 km (−63.1%)** | **65.72 min → 35.78 min (−45.6%)** | **16.31 ms** |

### 2. Advanced Charging Suite (`benchmarks_charging`, 120 Scenarios, `objective=pareto`)

Evaluated with `run_charging.py` against the charging `greedy` baseline under the default `pareto` objective (0 regressions vs. baseline on either distance or makespan).

| Difficulty | Cases | Completion Rate (`complete`) | Distance: `greedy` → Our C++ | Makespan: `greedy` → Our C++ | Avg Runtime |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Easy** | 39 | **100.0%** | 37.93 km → **37.04 km** (**−2.4%**) | 161.97 min → **142.53 min** (**−12.0%**) | 944.1 ms |
| **Medium** | 39 | **100.0%** | 78.22 km → **76.57 km** (**−2.1%**) | 153.82 min → **133.69 min** (**−13.1%**) | 1,635.6 ms |
| **Hard** | 39 | **100.0%** | 150.70 km → **148.47 km** (**−1.5%**) | 146.57 min → **137.90 min** (**−5.9%**) | 2,012.2 ms |
| **Edge** | 3 | **100.0%** | 2.00 km → **2.00 km** (0.0%) | 6.67 min → **6.67 min** (0.0%) | 12.5 ms |
| **Total** | **120** | **100.0%** | **86.78 km → 85.23 km (−1.8%)** | **150.43 min → 134.76 min (−10.4%)** | **1,492.7 ms** |

### Key Highlights
* **100% Feasibility:** Across all 1,000 base scenarios and 120 charging scenarios, `complete: true`, `unmet_target: 0`, `low_left: 0`, every van finishes empty, and all arrivals occur within `deadline_minutes`.
* **Online Dynamic Re-Planning:** During simulation (`simulate_dynamic` / `simulate_charging`), whenever scheduled road closures (`events`) block an upcoming road edge, the solver runs Time-Dependent A\* from the van's current node and logs the detour to `<solution>.reroutes.json`.
* **Sub-30 ms Base Execution:** Even on large graphs (`Hard`, 64 nodes and 224 directed edges), base solving and dynamic simulation complete in **27.53 ms** on average (**16.31 ms** overall).

---

## Solver Architecture

### Base Solver (`solver_v2.cpp`)
1. **Zero-Dependency Flat JSON Parser (`JStore` / `JReader`):**
   * Stores JSON values, arrays, and object fields in contiguous flat vectors without recursive structural copies.
   * Uses standard C file I/O (`stdio`) for reliable cross-platform execution on Windows (MinGW64) and Linux.
2. **Time-Dependent A\* Router (`time_dependent_astar`):**
   * Computes minimum-time paths on a directed road graph using period-specific travel times (`morning`, `daytime`, `evening`, `night`) and active road closures.
   * Incorporates a Euclidean speed heuristic when node coordinates (`x_km`, `y_km`) are present and outputs exact `edge_ids` sequences.
3. **Multi-Stop Capacity-Aware Planner + Fallback (`build_stop_plan`):**
   * **Primary Stage (`solve_multistop`):** Tracks remaining van capacity (`capacity = 10`) to batch multiple surplus pickups and deficit drop-offs along a single tour, eliminating redundant shuttle trips.
   * **Fallback Stage (`solve_pairwise`):** Automatically falls back to safe `pickup -> drop` pair scheduling under tight deadline constraints.
4. **Online Dynamic Simulator (`simulate_dynamic`):**
   * Executes the stop plan step-by-step along the road graph, dynamically re-routing around road closures as they occur and exporting `<solution>.reroutes.json` for visualizer playback.

### Advanced Charging Solver (`solver_charging.cpp`)
* Extends the model with discharged scooters (`low`) and charging depots (`charging_stations` with finite `slots` and `charge_minutes`).
* Generates 3 complete seed plans (`immediate`, `deferred`, and readiness-aware `nowait`) and refines self-contained van jobs with **Tabu Search** (*relocate* + *swap* neighborhoods with tabu tenure and aspiration criterion).
* Supports selectable CLI objectives: `pareto` (default), `distance`, `makespan`, `balanced`, and `nowait`.

---

## Project Structure

```text
HACKATHON/
├── benchmarks_v2/
│   ├── cases/                  # 1,000 base input scenario JSON files
│   ├── reference/              # Reference solutions for edge cases
│   ├── benchmark.py            # Official evaluator and greedy baseline
│   └── manifest.json           # Dataset manifest
├── benchmarks_charging/        # 120 charging scenarios & evaluator
├── results/
│   ├── solutions/              # Base solution JSON & *.reroutes.json files
│   ├── charging/               # Charging solution JSON & *.reroutes.json files
│   ├── v2_comparison.csv       # Detailed metrics across all 1,000 base cases
│   └── charging_comparison.csv # Detailed metrics across all 120 charging cases
├── solver_v2.cpp               # Base C++ solver source code
├── solver_v2.exe               # Compiled base executable
├── solver_charging.cpp         # Advanced charging C++ solver source code
├── solver_charging.exe         # Compiled charging executable
├── run_v2.py                   # Base batch evaluation and comparison runner
├── run_charging.py             # Charging batch evaluation and comparison runner
├── vizualizator.html           # Interactive web route visualizer
├── vizualizator_pic.png        # Visualizer preview screenshot
├── photo.png                   # Team photo
└── README.md                   # Project documentation

```

---

## Build and Run

### Base Solver (`benchmarks_v2`)

1. **Compile the C++ Solver**

```bash
g++ -O2 -std=c++17 -static solver_v2.cpp -o solver_v2.exe

```

2. **Solve and Evaluate a Single Case**

```bash
mkdir -p results
./solver_v2.exe benchmarks_v2/cases/edge_closure_detour.json results/sol.json
python benchmarks_v2/benchmark.py evaluate benchmarks_v2/cases/edge_closure_detour.json results/sol.json

```

This generates both `results/sol.json` (routes with `edge_ids`) and `results/sol.reroutes.json` (dynamic detour events).

3. **Run All 1,000 Scenarios**

```bash
python run_v2.py

```

This writes per-case metrics to `results/v2_comparison.csv`, saves individual solution and reroute files to `results/solutions/`, and prints the summary table.

### Charging Solver (`benchmarks_charging`)

1. **Compile the Charging Solver**

```bash
g++ -O2 -std=c++17 -static solver_charging.cpp -o solver_charging.exe

```

2. **Run All 120 Charging Scenarios**

```bash
python run_charging.py

```

This writes per-case metrics to `results/charging_comparison.csv`, saves solution and reroute files to `results/charging/`, and prints the summary table.

---

## Route Visualization (`vizualizator.html`)

1. Open `vizualizator.html` in any modern web browser.
2. Select **Base** or **Advanced · charging** mode in the top bar (or let it auto-detect when loading a charging case).
3. In the **1 · Benchmark input** panel, load:
* **📂 Case JSON** — a scenario file from `benchmarks_v2/cases/` or `benchmarks_charging/cases/`;
* **🚚 Solution JSON** — the corresponding output file from `results/solutions/` or `results/charging/`;
* **⟳ Reroute log (optional)** — the matching `*.reroutes.json` file to display `⟳` reroute markers on the map.


4. Click **▶ Start** to animate van trajectories, scooter pickups/drop-offs, charging depot operations, and road-closure detours.

```

```

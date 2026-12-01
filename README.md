<div align="center">
  <img src="./photo.png" alt="Team on an E-Scooter" width="600"/>
</div>

# 🛴 Smart Rebalancing and Routing of Shared Scooters

> **Course:** Introduction to Artificial Intelligence (Fall 2026) — Innopolis University  
> **Task:** Dynamic fleet allocation, routing, and real-time re-planning for urban electric scooter-sharing services (e.g., Whoosh, Urent, Yandex Go).

---

## 📌 Overview

Urban scooter-sharing networks suffer from strong spatial-temporal demand imbalances throughout a working day:
* **Morning (07:00–10:00):** Commuters travel from residential areas to public transit hubs and universities.
* **Daytime (10:00–17:00):** Demand concentrates in business centers, shopping malls, and tourist/park zones.
* **Evening (17:00–22:00):** Reverse flow back to residential districts, bars, restaurants, and embankments.
* **Night (22:00–07:00):** Low organic demand; primary window for bulk redistribution before morning peak.

This C++17 prototype models the city as a **time-dependent weighted road graph** and solves the Capacitated Vehicle Routing & Rebalancing problem for a fleet of **2–5 vans** (capacity: **10 scooters**, initially empty), including **real-time mid-route re-planning** when roads are blocked by accidents or repairs.

---

## 🧠 AI Methodology & Algorithms

To comply with course requirements and solve an NP-hard routing problem within sub-millisecond runtime, the system uses a two-level classical AI architecture:

1. **Lower Level — A\* Search (`a_star`)**
   * Finds the minimum-time path between any two city zones on a dynamic weighted graph where edge weights represent travel times affected by time-of-day traffic multipliers.
   * Uses an **admissible Euclidean heuristic** $h(u, v) = \frac{\text{dist}(u, v)}{40\text{ km/h}} \times 60$, guaranteeing optimal shortest paths while dynamically bypassing blocked edges (`blocked_edges`).

2. **Upper Level — Greedy Construction + Local Search (`Hill Climbing`)**
   * **Phase 1 (Greedy Construction):** Iteratively selects the van with the lowest accumulated working time to balance fleet workload, picking the next pickup/drop-off action maximizing transferred scooters per minute of travel while strictly enforcing $0 \le \text{load} \le 10$.
   * **Phase 2 (Hill Climbing Local Search):** Refines the initial schedule until a local optimum is reached using two neighborhood operators:
     * *Intra-route Swap:* Reorders stops within a single van's route to eliminate backtracking.
     * *Inter-route Relocate:* Transfers balanced pickup–drop-off pairs from heavily loaded vans to underutilized vans to minimize overall completion time.

---

## 📊 Key Features & Outputs

For every scenario, the solver outputs all deliverables specified in the hackathon brief:
* **Allocation Plan:** Zone assignments, initial/final loads, working time, and distance per van.
* **Route Sheets:** Step-by-step node sequences along the road graph, arrival timestamps, and loading/unloading actions (with automatic merging of consecutive same-node operations).
* **Final Metric 1 (Makespan):** Total time to complete all rebalancing tasks (maximum time among all vans).
* **Final Metric 2 (Total Distance):** Combined distance (in km) traveled by the entire fleet.
* **Real-Time Re-planning:** Freezes van coordinates and cargo states at the exact timestamp $t$ of a road blockage and re-optimizes remaining routes on the fly.

---

## 🚀 Build & Run

### Prerequisites
* Any C++17 compatible compiler (`g++`, `clang++`, or MSVC). No external libraries required.

### Compilation
```bash
g++ -O3 -std=c++17 main.cpp -o rebalancer
```

### Execution
```bash
./rebalancer
```

Upon launch, the program automatically:
1. Runs the **Easy / Medium / Hard** benchmark suite comparing `Greedy Baseline` vs. `A* + Local Search`.
2. Simulates a **Morning Peak** scenario (`5x5` city graph, `3` vans) and prints the full initial plan.
3. Simulates a **Real-Time Road Blockage** at $t = 5.0\text{ min}$ right ahead of `Van #1` and prints the re-planned routes.
4. Enters **Interactive Mode**, allowing you to block any road (`u v`) in real time and observe instant route recalculation.

---

## 📈 Benchmark Results (Greedy Baseline vs. A\* + Local Search)

| Scenario | Greedy Time | A\* + LS Time | Greedy Distance | A\* + LS Distance | Unresolved |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Easy** (4×4, 2 vans, Morning) | 77 min | **50 min** (-35%) | 42.22 km | **30.72 km** | 0 |
| **Medium** (5×5, 3 vans, Daytime) | 55 min | **44 min** (-20%) | 59.08 km | **51.84 km** | 0 |
| **Medium** (5×5, 4 vans, Evening) | 41 min | **41 min** (0%) | 37.60 km | **36.72 km** | 0 |
| **Hard** (7×7, 5 vans, Night) | 45 min | **36 min** (-20%) | 70.56 km | **68.70 km** | 0 |

---

## 📁 Project Structure

```text
├── main.cpp        # City graph generator, A* pathfinder, Hill Climbing solver, real-time simulator
├── photo.png       # Team cover illustration
├── README.md       # Project documentation, methodology, and benchmark results
└── .gitignore      # C++ build artifacts and IDE exclusions
```

---

## 👥 Team & Contributions

* **Member 1:** Core C++ Architecture, A\* Pathfinder & Hill Climbing Local Search
* **Member 2:** Real-Time Event Simulation & Dynamic Route Re-planning
* **Member 3:** Benchmark Suite Design & Comparative Evaluation
* **Member 4:** Presentation, Visuals & Documentation
* **Member 5:** Edge-Case Testing & Validation

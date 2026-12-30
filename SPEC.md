# Technical Specification (SPEC) — Modern Smart Elevator Simulator, Algorithm Benchmark & Fleet Lab

> **Related Documents:** [STS.md](STS.md) | [CONTRACT.md](CONTRACT.md)  
> **Engineering Standards:** ISO 8100-32:2020 | CIBSE Guide D:2020 | EN 81-20  
> **Runtime:** Java 17+ (Core Engine, Algorithms, Local HTTP Server) + HTML5/JS/SVG Web Dashboard

---

## 1. Purpose & Scope

This document specifies the architecture, physical models, allocation strategies, published traffic workloads, fleet experiments, presentation interface, and verification criteria required to fulfill the four project goals:
1. Build a **presentable, physically accurate modern elevator simulator** reflecting contemporary door opening, boarding, and travel times.
2. Benchmark the **4 modern elevator allocation strategies** (**Rolling-Horizon MPC / ALNS / Tabu**, **Predictive / Stochastic Dispatching**, **Exact MILP / Branch-and-Bound**, and **Deep Reinforcement Learning**) on the simulator.
3. Evaluate performance using **publicly available industry-standard traffic data** and propose a **combined hybrid strategy** to improve performance.
4. Benchmark the **new hybrid strategy** against the 4 modern baselines and test whether **heterogeneous elevator fleets** (e.g., 2 small quick + 1 large capacity vs. 3 standard elevators) improve performance.

---

## 2. Data Contract & Schema Compatibility

- **Strict Preservation of [CONTRACT.md](CONTRACT.md):**
  - All building/fleet configurations (`SimulationConfig`), passenger calls (`Request`), assignments (`Response`), live state reports (`ElevatorState`), and event logs (`output.csv`) MUST remain 100% compliant with [CONTRACT.md](CONTRACT.md) (`additionalProperties: false`, deterministic `seed`, and all 8 semantic validation rules).
- **Modern Physics Layering:**
  - Modern drive and door parameters not present in the base `CONTRACT.md` schema (jerk $j$, motor start delay $t_{sd}$, EN 81-20 door pre-opening gain, light-curtain dwell, and alighting speed factor) are supplied via a dedicated `ModernPhysics` engine configuration profile.
  - Legacy `CONTRACT.md` mode remains selectable so all baseline contract tests remain bit-for-bit reproducible.

---

## 3. Modern Elevator Physics & Timing Specification

### 3.1 7-Segment Jerk-Limited S-Curve Flight Kinematics (ISO 8100-32 / CIBSE Guide D)
For a flight of distance $d = |f_{\text{dst}} - f_{\text{src}}|$ floors, given rated speed $v$ (floors/s), max acceleration $a$ (floors/s²), and max jerk $j = j_{\text{m/s}^3} / H_{\text{floor}}$ (floors/s³):

1. **Acceleration-limited regime** ($a^2 < v j$):
   - **Pure jerk-limited** ($d \le \frac{2a^3}{j^2}$):
     $$T_{\text{flight}} = \left(\frac{32\,d}{j}\right)^{1/3}$$
   - **Reaches max $a$, not max $v$** ($\frac{2a^3}{j^2} < d \le \frac{v^2}{a} + \frac{va}{j}$):
     $$T_{\text{flight}} = \frac{a}{j} + \sqrt{\left(\frac{a}{j}\right)^2 + \frac{4d}{a}}$$
   - **Full 7-segment S-curve** ($d > \frac{v^2}{a} + \frac{va}{j}$):
     $$T_{\text{flight}} = \frac{d}{v} + \frac{v}{a} + \frac{a}{j}$$
2. **Jerk-limited peak velocity regime** ($a^2 \ge v j$):
   - Short ($d \le 2v\sqrt{v/j}$): $T_{\text{flight}} = (32d/j)^{1/3}$; Long: $T_{\text{flight}} = \frac{d}{v} + 2\sqrt{\frac{v}{j}}$.
3. **Total Flight Duration:** $T_{\text{total\_flight}} = t_{sd} + T_{\text{flight}}$, where $t_{sd} = 0.5\text{ s}$ is the ISO 8100-32 motor start delay.

### 3.2 Modern Door, Pre-Opening & Passenger Transfer Model
| Parameter | Modern Office Standard | Source / Rationale |
|---|---|---|
| Floor-to-floor height ($H_{\text{floor}}$) | `3.5 m` (Office) / `3.0 m` (Residential) | CIBSE Guide D:2020 |
| Jerk limit ($j$) | `1.0 m/s³` (Office) / `0.8 m/s³` (Residential) | ISO 8100-32 comfort standard |
| Motor start delay ($t_{sd}$) | `0.5 s` | ISO 8100-32 door-lock to brake-release |
| Door opening time ($t_{\text{open}}$) | `1.5–2.1 s` (by door width: 900–1200 mm) | Center-opening modern VVVF door operator |
| **EN 81-20 Door Pre-Opening (ADO)** | `-0.5 s` effective gain on flight arrival (min `0.8 s`) | Permitted inside ±150–200 mm unlocking zone; **disabled** when already parked |
| Door closing time ($t_{\text{close}}$) | `2.0–2.8 s` (by door width/mass) | EN 81-20 ≤ 10 J kinetic energy safety cap |
| Infrared light-curtain dwell | `1.0 s` after last passenger transfer | Modern multi-beam photocell clearance |
| Passenger boarding time | `0.85–1.10 s/pax` (normal, clamped at `min`) | CIBSE Guide D / ISO 8100-32 by door width |
| Passenger alighting time | `0.85 ×` boarding time | Passengers exit ~15% faster than boarding |

- **Capacity & Full-Car Retry:** Both `max_persons` and `max_weight_kg` (75 kg/passenger) are strictly enforced. If an assigned car arrives full, waiting passengers cannot board and immediately re-issue a retry `Request` at door-open time.

---

## 4. Allocation Algorithms Specification

All strategies implement a single decoupled interface (`ElevatorAllocator`: `initialize`, `onStateUpdate`, `allocate`) and strictly enforce reachability and capacity constraints.

### 4.1 The 4 Modern Strategies Benchmarked

1. **Rolling-Horizon Re-Optimization (MPC / ALNS / Tabu) — `RollingHorizonMpcAlgorithm.java`:**
   - On every call arrival, re-optimizes the global car-to-call assignment over all currently unboarded waiting calls + the new call via deterministic Tabu local search over full modern-physics kinematic schedules.
   - *Watch-out:* Myopic to unarrived future calls (no proactive parking).
2. **Predictive / Stochastic Dispatching — `PredictiveStochasticAlgorithm.java`:**
   - Maintains an online exponentially-weighted arrival-rate estimator $\hat{\lambda}(f_{\text{src}}, t)$ across floors, adds expected future response cost to top-$K$ demand hotspots, and proactively repositions idle cars via `suggestParkingFloor()` to uncovered high-$\lambda$ floors.
3. **Exact MILP / Branch-and-Bound — `BranchAndBoundAlgorithm.java`:**
   - Solves the active snapshot assignment problem via best-first Branch-and-Bound with greedy warm-start upper bounds, admissible minimum-direct-flight lower-bound pruning, and a deterministic node budget cap (`MAX_NODES = 1500`) to remain real-time even under >20 simultaneous calls.
4. **Deep Reinforcement Learning (Neural Q-Network) — `ReinforcementLearningAlgorithm.java`:**
   - Evaluates candidate car assignments using a 2-layer MLP (`12 state-action features → 24 Leaky-ReLU hidden units → Q(s,a)`) with deterministic offline TD pretraining + online `TD(0)` updates and starvation-preventing quadratic reward shaping.

### 4.2 Proposed Strategy — Hybrid Adaptive (`HybridAdaptiveAlgorithm.java`)
Combines the strongest mechanisms of the four modern strategies while directly addressing each watch-out:
1. **Online Traffic-Regime Detector + Predictive $\hat{\lambda}(f_{\text{src}}, t)$ Proactive Parking:** Continuously estimates live arrival rates and classifies traffic (`UP_PEAK`, `DOWN_PEAK`, `LUNCH_TWO_WAY`, `INTERFLOOR`, `BALANCED`), proactively parking idle cars at the lobby during Up-Peak or at uncovered high-$\lambda$ hotspots otherwise.
2. **Modern-Physics Marginal Cost Core:** Simulates exact S-curve flight times, pre-opening, dwell, and alighting speeds inside the cost evaluator.
3. **Regime-Adaptive Blending & Soft Sectoring:** Uses fast lobby turnaround ($\lambda = 0.15$) + capacity-weighted vertical sectoring in Up-Peak, and full system marginal-cost grouping ($\lambda = 0.95\text{–}1.00$) in Lunch, Down-Peak, and Inter-Floor regimes.
4. **Lobby-Batch Capacity Guard:** Penalizes assignments that would exceed `max_persons` at lobby pickup, preventing full-car retry cascades.
5. **Automatic Heterogeneous Fleet-Class Routing:** Detects fleet asymmetry (`maxPersons` ratio $\ge 1.35$ or `maxSpeed` ratio $\ge 1.20$) and steers long-distance and inter-floor trips toward fast agile cars while directing lower/mid-zone lobby batches toward high-capacity cars.

---

## 5. Published Traffic Benchmark Suite

All traffic datasets are generated deterministically from a shared `seed` using conditional Poisson / non-homogeneous Poisson arrival processes modeled on **ISO 8100-32:2020 Annex E**, **CIBSE Guide D**, and **Siikonen's office demand curves**:

| Scenario ID | Published Standard / Basis | Traffic Mix (In / Out / Inter) | Duration & Volume |
|---|---|---|---|
| `iso_up_peak` | ISO 8100-32 Morning Up-Peak | 85% / 10% / 5% | 600 s • 220 pax |
| `iso_lunch_peak` | ISO 8100-32 Midday Lunch Peak | 40% / 40% / 20% | 600 s • 220 pax |
| `iso_down_peak` | ISO 8100-32 Evening Down-Peak | 20% / 60% / 20% | 600 s • 240 pax |
| `siikonen_full_day` | Siikonen 5-Phase Full-Day Office Curve | Time-varying (Up → AM → Lunch → PM → Down) | 1500 s • 480 pax |
| `cibse_interfloor` | CIBSE Heavy Inter-Floor Campus | 15% / 15% / 70% | 600 s • 200 pax |
| `cibse_burst_lobby` | Clustered Transit / Meeting Bursts | 55% / 30% / 15% (groups of 3–8 pax) | 600 s • 240 pax |

---

## 6. Heterogeneous Fleet Experiment Specification

All fleet configurations serve the same 19-floor modern office building (Floors `0..18`, Lobby `0`, 1200 occupants) and are tested on **identical seeded passenger request streams**:

| Fleet ID | Composition | Total Capacity | Speed / Accel | Door Open / Close / Board |
|---|---|---|---|---|
| `3std` (Baseline) | 3 × Standard (`E1–E3`, 13 pax, 1000 kg) | **39 pax** | 0.75 fl/s (2.6 m/s) / 0.30 fl/s² | 1.8 s / 2.4 s / 1.00 s |
| `2quick_1large` | 2 × Small Quick (`Q1–Q2`, 8 pax, 630 kg) + 1 × Large (`L1`, 21 pax, 1600 kg) | **37 pax** | Q: 1.00 fl/s (3.5 m/s) / 0.35 fl/s²<br>L: 0.57 fl/s (2.0 m/s) / 0.23 fl/s² | Q: 1.5 s / 2.0 s / 1.10 s<br>L: 2.1 s / 2.8 s / 0.85 s |
| `2std_1express` | 2 × Standard (`E1–E2`, `0..18`) + 1 × High-Zone Express (`X1`, `[0, 10..18]`, 13 pax) | **39 pax** | E: 0.75 fl/s / 0.30 fl/s²<br>X: 1.05 fl/s (3.7 m/s) / 0.34 fl/s² | E: 1.8 s / 2.4 s / 1.00 s<br>X: 1.7 s / 2.3 s / 0.95 s |

**Evaluation Metrics (KPIs):** Mean Wait Time, Mean Travel Time, Mean Total Time, P95 Tail Latency, Max Total Time, Total Stops, and Full-Car Retries — plus an EN 81-20 Door Pre-Opening A/B comparison (ADO ON vs. OFF).

---

## 7. Modern Web Dashboard Specification

Served locally by an embedded zero-dependency Java HTTP server (`http://localhost:8080`) with three interactive views:
1. **Live Animated Simulator (`/api/simulate`):**
   - 60 FPS HTML5 Canvas rendering of all shafts, shaded non-served express floors, smooth S-curve car positions, animated door states, color-coded occupancy bars, floor waiting counts, play/pause/speed (`1×–30×`), timeline scrubber, and live toggles for fleet, traffic scenario, algorithm, seed, ISO 8100-32 physics, and EN 81-20 door pre-opening.
2. **Algorithm Benchmark Suite (`/api/benchmark`):**
   - Interactive grouped SVG bar charts and highlight tables comparing all 5 algorithms across all 6 published traffic profiles, with metric selector (`Avg Total`, `Avg Wait`, `P95`, `Stops`, `Retries`) and EN 81-20 Door Pre-Opening impact summary.
3. **Heterogeneous Fleet Lab:**
   - Direct side-by-side comparison of `3 Standard` vs. `2 Small Quick + 1 Large` vs. `2 Standard + 1 High-Zone Express` across every algorithm and traffic profile, displaying percentage deltas against the `3 Standard` baseline.

---

## 8. Verification & Acceptance Criteria

1. **Contract Compliance:** All building/fleet JSON files pass strict `CONTRACT.md` validation (zero unknown keys, all 8 semantic rules).
2. **Kinematic Accuracy:** Unit tests verify analytical equality for all S-curve flight regimes (jerk-limited, acceleration-limited, full 7-segment, and convergence to trapezoidal as $j \to \infty$) and verify EN 81-20 door pre-opening applies only on flight arrival.
3. **Deterministic Benchmarks:** Re-running any `(fleet, scenario, algorithm, seed)` tuple produces identical metrics and event logs (`ASSIGN <= PICKUP <= DROPOFF`).
4. **End-to-End Web API Health:** Local dashboard server responds `HTTP 200` on `/`, `/api/benchmark`, and `/api/simulate` with valid JSON payloads.
5. **Automated Test Suite:** All unit and integration tests pass with zero failures.

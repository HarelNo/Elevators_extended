# System Technical Specification (STS) — Modern Smart Elevator Simulation, Benchmarking & Fleet Optimization Platform

> **Related Documents:** [SPEC.md](SPEC.md) | [CONTRACT.md](CONTRACT.md)  
> **Industry Standards Referenced:** ISO 8100-32:2020 | CIBSE Guide D:2020 | EN 81-20  
> **Target Stack:** Java 17+ Simulation & Optimization Engine + Modern Web Dashboard (HTML5 Canvas / Interactive Charts)

---

## 1. The Problem

### 1.1 Background & Motivation
Modern high-rise and mid-rise buildings rely heavily on vertical transportation systems whose real-world performance is governed by two coupled factors:
1. **The Group Control Algorithm** — how incoming passenger calls are assigned to cars in real time across shifting traffic regimes (morning up-peak, midday two-way lunch peak, evening down-peak, heavy inter-floor traffic, and clustered transit bursts).
2. **The Physical Fleet Architecture** — not just how many elevators a building has, but *what types* of elevators (e.g., a uniform bank of standard cars vs. a **heterogeneous fleet** combining small high-speed agile cars with a large-capacity workhorse car, or a high-zone express car).

Many academic and prototype elevator simulators suffer from three major gaps:
- **Unrealistic legacy timing assumptions:** Using rough estimates or simplified constant-acceleration motion while ignoring modern drive dynamics (jerk-limited S-curves, motor start delay, EN 81-20 safe door pre-opening, infrared light-curtain dwell, and realistic boarding/alighting speeds).
- **Lack of standardized public traffic benchmarks:** Testing algorithms only on uniform random calls instead of published industry demand profiles (ISO 8100-32 and Siikonen full-day curves).
- **Homogeneous fleet bias:** Assuming all elevators in a bank are identical, leaving unanswered whether a mixed fleet paired with a fleet-aware hybrid control strategy can outperform a conventional uniform bank.

### 1.2 Core Project Goals
This project addresses those gaps through four integrated objectives:
1. **Presentable, Modern-Day Accurate Simulator:** Upgrade the simulation engine to model modern elevator physics and door/boarding timings grounded in published engineering standards (ISO 8100-32, CIBSE Guide D, EN 81-20) — not rough estimates — and present the results through a modern interactive Web Dashboard with live animation and visual analytics.
2. **Benchmark the 4 Modern Optimization & Learning Strategies:** Evaluate **Rolling-Horizon Re-Optimization (MPC / ALNS / Tabu)**, **Predictive / Stochastic Dispatching**, **Exact MILP / Branch-and-Bound**, and **Deep Reinforcement Learning (PPO / DQN / Q-Network)** on a level, deterministic playing field under modern physics.
3. **Public-Data Performance Analysis & Hybrid Strategy Synthesis:** Use publicly available industry-standard traffic profiles (ISO 8100-32 / CIBSE Guide D / Siikonen office curves) to expose where each of the 4 algorithms excels or fails, and design a **combined Hybrid Adaptive strategy** that improves performance across regimes.
4. **Head-to-Head & Heterogeneous Fleet Testing:** Test the proposed Hybrid Adaptive strategy against all 4 modern baselines, and empirically investigate whether **heterogeneous elevator fleets** (specifically **2 small quick elevators + 1 large-capacity elevator** vs. **3 standard elevators**, plus a **zoned express** variant) improve vertical transportation performance.

---

## 2. Problem Details

### 2.1 Online Group-Control Formulation
Consider a building with floor set $F$ (integer floors, lobby $l \in F$) and elevator bank $E = \{e_1, \dots, e_m\}$. Each elevator $e \in E$ has its own static capabilities: served floor subset $F_e \subseteq F$, capacity (`max_persons`, `max_weight_kg`), rated speed $v_e$, acceleration $a_e$, door opening/closing times, and door-width-dependent passenger transfer times.

Passengers arrive sequentially as an online stream:
$$R = \{(id_i, t_i, s_i, d_i)\}_{i=1}^{N}, \quad t_1 \le t_2 \le \dots \le t_N, \quad s_i, d_i \in F, \quad s_i \neq d_i$$

At each arrival $t_i$, the controller has no knowledge of future calls ($t > t_i$) and must immediately return an irrevocable assignment $e \in E$ such that $s_i, d_i \in F_e$.

**Primary Optimization Objective:** Minimize mean and tail (P95 / Max) passenger journey time:
$$T_i = \underbrace{(t_{\text{PICKUP}}(i) - t_{\text{ASSIGN}}(i))}_{\text{Waiting Time } W_i} + \underbrace{(t_{\text{DROPOFF}}(i) - t_{\text{PICKUP}}(i))}_{\text{In-Car Travel Time } J_i}$$
while minimizing total elevator stops (energy/wear proxy) and full-car overflow retries.

### 2.2 Modern-Day Physical Accuracy Requirements
To reflect modern elevators rather than coarse estimates, the simulator must model:
1. **7-Segment Jerk-Limited S-Curve Kinematics (ISO 8100-32 / CIBSE Guide D):**
   - Modern variable-voltage variable-frequency (VVVF) traction drives limit jerk ($j \approx 0.8\text{–}1.2\text{ m/s}^3$) for passenger comfort, producing S-curve velocity profiles rather than abrupt triangular/trapezoidal acceleration jumps.
2. **Motor Start Delay ($t_{sd}$):**
   - After doors mechanically lock, modern safety chains incur a brief interlock/brake-release delay ($t_{sd} \approx 0.5\text{ s}$ per ISO 8100-32) before car motion begins.
3. **Safe Advanced Door Opening / Pre-Opening (EN 81-20):**
   - Permitted and widely deployed in modern commercial elevators *strictly inside the monitored unlocking zone* (±150–200 mm from landing level at leveling speed). Begins opening doors ~0.5 s before full standstill on flight arrival (never when already parked), measurably reducing round-trip times without compromising safety.
4. **Door Closing Kinetic-Energy Limits & Light-Curtain Dwell:**
   - EN 81-20 caps door closing kinetic energy ($\le 10\text{ J}$), making closing slower than opening (`2.0–2.8 s` depending on panel width/mass). Modern infrared light curtains also introduce a short clearance dwell (`~1.0 s`) after the last passenger crosses before doors close.
5. **Realistic Passenger Transfer Times:**
   - Per CIBSE Guide D / ISO 8100-32, transfer time depends on door width and building type (e.g., `0.85–1.10 s/pax` in modern offices), with alighting passengers exiting ~15% faster than boarding passengers.
6. **Strict `CONTRACT.md` Compatibility:**
   - All building configurations, requests, and event logs remain 100% compliant with [CONTRACT.md](CONTRACT.md), layering modern physical parameters cleanly without breaking existing contract validation.

### 2.3 Published Public Traffic Regimes
To evaluate algorithms fairly against real-world demand rather than toy workloads, the system must benchmark across published industry traffic templates:
- **ISO 8100-32 Morning Up-Peak:** ~85% incoming from lobby, 10% outgoing, 5% inter-floor (heavy lobby arrival surge).
- **ISO 8100-32 Midday Lunch Peak:** 40% incoming, 40% outgoing, 20% inter-floor (severe two-way contention).
- **ISO 8100-32 Evening Down-Peak:** 20% incoming, 60% outgoing, 20% inter-floor (upper-floor departure surge).
- **Siikonen Full-Day Office Curve:** Time-varying non-homogeneous Poisson cycle transitioning continuously through Morning Up-Peak → Mid-Morning Inter-Floor → Lunch Two-Way Peak → Afternoon Inter-Floor → Evening Down-Peak.
- **CIBSE Heavy Inter-Floor & Clustered Bursts:** High-frequency inter-floor traffic (70% inter-floor) and batched commuter/meeting-end arrivals (3–8 passengers arriving simultaneously).

### 2.4 Heterogeneous Fleet Hypothesis
A central research question of this project is whether **specializing the hardware mix** improves performance over a homogeneous bank of similar total capacity:
- **Baseline Fleet (3 Standard):** 3 × 13-person (1000 kg) modern traction cars @ 2.6 m/s (39 total capacity).
- **Heterogeneous Fleet (2 Small Quick + 1 Large Capacity):** 2 × 8-person (630 kg) high-speed agile cars @ 3.5 m/s with fast narrow doors + 1 × 21-person (1600 kg) high-capacity workhorse @ 2.0 m/s with wide 1200 mm doors (37 total capacity).
- **Zoned Express Comparison (2 Standard + 1 High-Zone Express):** 2 × 13-person all-floor cars + 1 × 13-person high-speed express car serving Lobby + upper half of the building (39 total capacity).

---

## 3. Planned Solutions

### 3.1 System Architecture
The platform decouples **traffic generation**, **physics simulation**, **allocation strategies**, and **visual presentation**:

```mermaid
flowchart LR
    CFG["Building & Fleet Configs (CONTRACT.md JSON)"] --> ENGINE["Discrete-Event Simulation Engine (ISO 8100-32 Modern Physics)"]
    TRAFFIC["Published Traffic Generator (ISO 8100-32 / Siikonen / CIBSE)"] --> ENGINE
    ENGINE -- "Request + ElevatorState" --> IF["<<interface>> ElevatorAllocator"]
    IF -- "Response (elevator_id)" --> ENGINE

    IF --- A1["1. Rolling-Horizon MPC / Tabu"]
    IF --- A2["2. Predictive / Stochastic Dispatch"]
    IF --- A3["3. Exact MILP / Branch-and-Bound"]
    IF --- A4["4. Deep RL (Neural Q-Network)"]
    IF --- A5["5. Hybrid Adaptive (Proposed)"]

    ENGINE --> BENCH["Benchmark & Fleet Study Suite"]
    ENGINE --> WEB["Modern Web Dashboard (Live Canvas + Benchmark Charts + Fleet Lab)"]
    BENCH --> WEB
```

### 3.2 Allocation Strategies Evaluated
The benchmark evaluates the **4 modern optimization & learning paradigms** plus our **proposed Hybrid Adaptive strategy**:

1. **Rolling-Horizon Re-Optimization (MPC / ALNS / Tabu):** Re-solves the global car-to-call assignment across active waiting calls on every arrival using deterministic Tabu / local search over full modern-physics schedules. Strong immediate win over greedy heuristics; myopic to *future* unarrived calls unless paired with parking.
2. **Predictive / Stochastic Dispatching:** Estimates live arrival rates $\lambda(f_{\text{src}}, f_{\text{dst}}, t)$ via exponentially-weighted demand tracking, scores assignments with stochastic lookahead over predicted hotspots, and proactively repositions idle cars toward uncovered high-$\lambda$ floors.
3. **Exact MILP / Branch-and-Bound:** Formulates active calls as a combinatorial Branch-and-Bound optimization tree with admissible kinematic lower-bound pruning and a deterministic node cap for provably optimal snapshot schedules on 2–6 cars.
4. **Deep Reinforcement Learning (Neural Q-Network):** Inspired by Crites & Barto's classic RL elevator control, modernized with a 2-layer MLP Q-network trained via Temporal-Difference Q-learning and starvation-preventing quadratic reward shaping.
5. **Proposed Hybrid Adaptive Strategy:** Combines the strengths of the four modern approaches while resolving their individual watch-outs:
   - **Online Traffic-Regime Detector** + **Online $\hat{\lambda}(f_{\text{src}}, t)$ Predictive Proactive Parking** (solving MPC's myopic watch-out).
   - **Regime-Adaptive Modern-Physics Marginal Cost Core** with capacity-weighted soft vertical sectoring during Up-Peak and full marginal-cost grouping during Lunch, Down-Peak, and Inter-Floor regimes.
   - **Lobby-Batch Capacity Guard** preventing full-car retry cascades.
   - **Heterogeneous Fleet-Class Routing:** Automatically detects speed/capacity asymmetry and steers high-volume lower/mid lobby batches to large-capacity cars while routing long-distance and inter-floor trips to fast agile cars.

### 3.3 Presentation & Verification Solution
- **Modern Web Dashboard:** Local zero-dependency web application providing (1) a smooth 60 FPS animated building simulator with interactive controls and physics toggles, (2) interactive algorithm benchmark charts across all 6 published traffic profiles, and (3) a Heterogeneous Fleet Lab showing exact percentage deltas against the 3-Standard baseline.
- **Automated Verification:** Full unit and integration test suite validating strict `CONTRACT.md` compliance, exact analytical S-curve kinematic equations, EN 81-20 door pre-opening rules, deterministic published traffic generation, and end-to-end execution of all 5 algorithms across all fleet configurations.

package com.elevators.algorithms;

import com.elevators.algorithms.ModernScheduleEvaluator.ActiveCall;
import com.elevators.algorithms.ModernScheduleEvaluator.CarEval;
import com.elevators.model.ContractModels.Elevator;
import com.elevators.model.ContractModels.ElevatorState;
import com.elevators.model.ContractModels.Request;
import com.elevators.model.ContractModels.Response;
import com.elevators.model.ContractModels.SimulationConfig;
import com.elevators.model.ContractValidator;
import com.elevators.model.ModernPhysics;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.TreeSet;

/**
 * Modern Strategy 1: Rolling-Horizon Re-Optimization (MPC / ALNS / Tabu Local Search).
 *
 * Core Idea:
 * Every time a new call arrives, instead of greedily inserting only the new call,
 * re-solves the global car-to-call assignment across all currently unboarded waiting
 * calls using a deterministic Tabu / Destroy-and-Repair (ALNS) local search over the
 * full modern-physics kinematic schedule.
 *
 * Watch-out (by design): Myopic to future unarrived calls (no proactive parking).
 */
public class RollingHorizonMpcAlgorithm implements ElevatorAllocator {

    private static final int MAX_TABU_ITERS = 18;
    private static final int MAX_REOPT_CALLS = 16;

    private final ModernPhysics physics;
    private SimulationConfig config;
    private final Map<String, Elevator> specs = new LinkedHashMap<>();
    private final Map<String, ElevatorState> states = new LinkedHashMap<>();
    private final Map<String, Integer> sweepDirections = new LinkedHashMap<>();
    private final Map<String, List<ActiveCall>> activeCalls = new LinkedHashMap<>();

    public RollingHorizonMpcAlgorithm() {
        this(ModernPhysics.MODERN_OFFICE);
    }

    public RollingHorizonMpcAlgorithm(ModernPhysics physics) {
        this.physics = physics != null ? physics : ModernPhysics.LEGACY_CONTRACT;
    }

    @Override
    public String getName() {
        return "Rolling-Horizon MPC / Tabu";
    }

    @Override
    public void initialize(SimulationConfig config) {
        ContractValidator.validateConfig(config);
        this.config = config;
        specs.clear();
        states.clear();
        sweepDirections.clear();
        activeCalls.clear();
        for (Elevator e : config.building().elevators()) {
            specs.put(e.id(), e);
            states.put(e.id(), ElevatorState.initial(e));
            sweepDirections.put(e.id(), 0);
            activeCalls.put(e.id(), new ArrayList<>());
        }
    }

    @Override
    public void onStateUpdate(ElevatorState state) {
        Objects.requireNonNull(state, "state must not be null");
        if (!specs.containsKey(state.elevatorId())) return;
        states.put(state.elevatorId(), state);

        List<Integer> queue = state.queue();
        if (queue.isEmpty()) {
            sweepDirections.put(state.elevatorId(), 0);
            if (state.persons() == null || state.persons() == 0) {
                activeCalls.get(state.elevatorId()).clear();
            }
        } else {
            int dir = Integer.compare(queue.get(0), state.floor());
            if (dir != 0) sweepDirections.put(state.elevatorId(), dir);
            Set<Integer> qSet = new TreeSet<>(queue);
            activeCalls.get(state.elevatorId()).removeIf(c -> {
                if (!c.boarded && (!qSet.contains(c.src) || c.src == state.floor())) {
                    c.boarded = true;
                }
                return c.boarded && !qSet.contains(c.dst);
            });
        }
    }

    @Override
    public Response allocate(Request request) {
        ContractValidator.validateRequest(request, config);

        List<Elevator> reachable = new ArrayList<>();
        List<Elevator> eligible = new ArrayList<>();
        for (Elevator e : specs.values()) {
            if (!e.serves(request.src(), request.dst())) continue;
            reachable.add(e);
            if (ModernScheduleEvaluator.hasCapacity(e, states.get(e.id()))) {
                eligible.add(e);
            }
        }
        List<Elevator> candidates = eligible.isEmpty() ? reachable : eligible;

        // Build current global snapshot: onboard (fixed) + waiting (movable in rolling horizon)
        Map<String, List<ActiveCall>> onboardByCar = new LinkedHashMap<>();
        List<ActiveCall> movableCalls = new ArrayList<>();
        Map<String, String> assignment = new HashMap<>();

        for (String id : specs.keySet()) {
            List<ActiveCall> fixed = new ArrayList<>();
            for (ActiveCall c : activeCalls.get(id)) {
                if (c.boarded) {
                    fixed.add(c.copy());
                } else {
                    if (movableCalls.size() < MAX_REOPT_CALLS) {
                        movableCalls.add(c.copy());
                        assignment.put(c.requestId, id);
                    } else {
                        fixed.add(c.copy());
                    }
                }
            }
            onboardByCar.put(id, fixed);
        }

        ActiveCall newCall = new ActiveCall(request.requestId(), request.timeS(), request.src(), request.dst(), false);
        movableCalls.add(newCall);

        // Initial greedy insertion for newCall
        String initBest = candidates.get(0).id();
        double initBestCost = Double.POSITIVE_INFINITY;
        for (Elevator e : candidates) {
            assignment.put(newCall.requestId, e.id());
            double cost = globalObjective(onboardByCar, movableCalls, assignment, request.timeS());
            if (cost < initBestCost) {
                initBestCost = cost;
                initBest = e.id();
            }
        }
        assignment.put(newCall.requestId, initBest);

        // Rolling-Horizon Tabu / ALNS local search: relocate & swap waiting calls globally
        double bestGlobalCost = initBestCost;
        String bestCarForNew = initBest;
        Set<String> tabuMoves = new HashSet<>();

        for (int iter = 0; iter < MAX_TABU_ITERS; iter++) {
            double bestMoveCost = Double.POSITIVE_INFINITY;
            String moveCallId = null;
            String moveTargetCar = null;

            for (ActiveCall c : movableCalls) {
                String curCar = assignment.get(c.requestId);
                List<Elevator> allowed = c.requestId.equals(newCall.requestId) ? candidates : reachableFor(c);
                for (Elevator e : allowed) {
                    if (e.id().equals(curCar)) continue;
                    String moveKey = c.requestId + "->" + e.id();
                    if (tabuMoves.contains(moveKey)) continue;

                    assignment.put(c.requestId, e.id());
                    double cost = globalObjective(onboardByCar, movableCalls, assignment, request.timeS());
                    assignment.put(c.requestId, curCar);

                    if (cost < bestMoveCost) {
                        bestMoveCost = cost;
                        moveCallId = c.requestId;
                        moveTargetCar = e.id();
                    }
                }
            }

            if (moveCallId == null || bestMoveCost >= bestGlobalCost - 1e-6) {
                break; // Local optimum reached
            }

            String prevCar = assignment.put(moveCallId, moveTargetCar);
            tabuMoves.add(moveCallId + "->" + prevCar);
            bestGlobalCost = bestMoveCost;
            bestCarForNew = assignment.get(newCall.requestId);
        }

        // Commit irrevocable assignment for newCall
        activeCalls.get(bestCarForNew).add(newCall);
        ElevatorState st = states.get(bestCarForNew);
        if (sweepDirections.getOrDefault(bestCarForNew, 0) == 0) {
            int dir = Integer.compare(request.src(), st.floor());
            if (dir == 0) dir = request.direction();
            sweepDirections.put(bestCarForNew, dir);
        }
        return new Response(request.requestId(), bestCarForNew);
    }

    private List<Elevator> reachableFor(ActiveCall c) {
        List<Elevator> list = new ArrayList<>();
        for (Elevator e : specs.values()) {
            if (e.serves(c.src, c.dst)) list.add(e);
        }
        return list;
    }

    private double globalObjective(Map<String, List<ActiveCall>> onboardByCar,
                                   List<ActiveCall> movable,
                                   Map<String, String> assignment,
                                   double nowS) {
        double sum = 0.0;
        for (Map.Entry<String, Elevator> entry : specs.entrySet()) {
            String id = entry.getKey();
            Elevator spec = entry.getValue();
            List<ActiveCall> carCalls = new ArrayList<>(onboardByCar.get(id));
            for (ActiveCall c : movable) {
                if (id.equals(assignment.get(c.requestId))) {
                    carCalls.add(c);
                }
            }
            if (carCalls.isEmpty()) continue;
            ElevatorState st = states.get(id);
            int dir = sweepDirections.getOrDefault(id, 0);
            CarEval eval = ModernScheduleEvaluator.evaluateCar(spec, st.floor(), dir, carCalls, nowS, physics);
            sum += eval.totalSystemTimeS() + 0.15 * eval.totalWaitTimeS();
        }
        return sum;
    }
}

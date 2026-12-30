package com.elevators.algorithms;

import com.elevators.algorithms.ModernScheduleEvaluator.ActiveCall;
import com.elevators.algorithms.ModernScheduleEvaluator.CarEval;
import com.elevators.model.ContractModels.Elevator;
import com.elevators.model.ContractModels.ElevatorState;
import com.elevators.model.ContractModels.Request;
import com.elevators.model.ContractModels.Response;
import com.elevators.model.ContractModels.SimulationConfig;
import com.elevators.model.ContractValidator;
import com.elevators.model.Kinematics;
import com.elevators.model.ModernPhysics;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.OptionalInt;
import java.util.Set;
import java.util.TreeSet;

/**
 * Modern Strategy 2: Predictive / Stochastic Dispatching.
 *
 * Core Idea:
 * 1. Estimates online arrival rates lambda(f_src, f_dst, t) via exponentially-weighted
 *    moving averages over observed origin floors and destination flows.
 * 2. Evaluates each candidate assignment by combining immediate marginal cost with
 *    expected future wait cost for high-lambda imminent arrivals (keeping fleet coverage
 *    balanced near predicted demand hotspots).
 * 3. Proactively repositions idle cars via suggestParkingFloor() to the highest-demand
 *    uncovered floor (e.g., Lobby during Morning Up-Peak, upper/mid zones during Down-Peak).
 */
public class PredictiveStochasticAlgorithm implements ElevatorAllocator {

    private static final double DECAY_RATE_PER_S = 0.008; // ~86s half-life for regime adaptation
    private static final double FUTURE_HORIZON_WEIGHT = 0.35;

    private final ModernPhysics physics;
    private SimulationConfig config;
    private int lobbyFloor = 0;
    private double lastDecayTimeS = 0.0;

    private final Map<String, Elevator> specs = new LinkedHashMap<>();
    private final Map<String, ElevatorState> states = new LinkedHashMap<>();
    private final Map<String, Integer> sweepDirections = new LinkedHashMap<>();
    private final Map<String, List<ActiveCall>> activeCalls = new LinkedHashMap<>();
    private final Map<Integer, Double> originRates = new HashMap<>(); // lambda(f_src, t)

    public PredictiveStochasticAlgorithm() {
        this(ModernPhysics.MODERN_OFFICE);
    }

    public PredictiveStochasticAlgorithm(ModernPhysics physics) {
        this.physics = physics != null ? physics : ModernPhysics.LEGACY_CONTRACT;
    }

    @Override
    public String getName() {
        return "Predictive / Stochastic Dispatch";
    }

    @Override
    public void initialize(SimulationConfig config) {
        ContractValidator.validateConfig(config);
        this.config = config;
        this.lastDecayTimeS = 0.0;
        specs.clear();
        states.clear();
        sweepDirections.clear();
        activeCalls.clear();
        originRates.clear();

        Set<Integer> floors = config.building().floors().toSortedSet();
        this.lobbyFloor = (config.building().metadata() != null && config.building().metadata().lobbyFloor() != null)
                ? config.building().metadata().lobbyFloor()
                : floors.stream().mapToInt(Integer::intValue).min().orElse(0);

        // Weak uniform prior + slight lobby prior
        for (int f : floors) {
            originRates.put(f, f == lobbyFloor ? 1.5 : 0.15);
        }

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

    private void updateArrivalRates(Request req) {
        double dt = Math.max(0.0, req.timeS() - lastDecayTimeS);
        if (dt > 0.0) {
            double decay = Math.exp(-DECAY_RATE_PER_S * dt);
            for (Map.Entry<Integer, Double> e : originRates.entrySet()) {
                e.setValue(Math.max(0.05, e.getValue() * decay));
            }
            lastDecayTimeS = req.timeS();
        }
        originRates.merge(req.src(), 1.0, Double::sum);
    }

    @Override
    public Response allocate(Request request) {
        ContractValidator.validateRequest(request, config);
        updateArrivalRates(request);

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

        // Top-3 predicted hotspot floors for stochastic lookahead
        List<Map.Entry<Integer, Double>> topHotspots = originRates.entrySet().stream()
                .sorted(Map.Entry.<Integer, Double>comparingByValue().reversed())
                .limit(3)
                .toList();
        double totalHotspotWeight = topHotspots.stream().mapToDouble(Map.Entry::getValue).sum();

        String bestId = null;
        double bestScore = Double.POSITIVE_INFINITY;

        for (Elevator e : candidates) {
            ElevatorState st = states.get(e.id());
            int dir = sweepDirections.getOrDefault(e.id(), 0);
            List<ActiveCall> existing = activeCalls.get(e.id());

            CarEval before = ModernScheduleEvaluator.evaluateCar(e, st.floor(), dir, existing, request.timeS(), physics);

            List<ActiveCall> withNew = new ArrayList<>(existing.size() + 1);
            for (ActiveCall c : existing) withNew.add(c.copy());
            withNew.add(new ActiveCall(request.requestId(), request.timeS(), request.src(), request.dst(), false));
            CarEval after = ModernScheduleEvaluator.evaluateCar(e, st.floor(), dir, withNew, request.timeS(), physics);

            double marginalCost = after.totalSystemTimeS() - before.totalSystemTimeS();

            // Stochastic lookahead: expected response time from this car's projected terminal floor to top-3 lambda hotspots
            int terminalFloor = request.dst();
            if (!existing.isEmpty()) {
                terminalFloor = existing.get(existing.size() - 1).dst;
            }
            double expectedFutureEta = 0.0;
            for (Map.Entry<Integer, Double> hs : topHotspots) {
                if (e.floors().contains(hs.getKey())) {
                    double prob = hs.getValue() / Math.max(1e-6, totalHotspotWeight);
                    expectedFutureEta += prob * Kinematics.travelTime(terminalFloor, hs.getKey(), e, physics);
                }
            }

            double score = marginalCost + FUTURE_HORIZON_WEIGHT * expectedFutureEta;
            if (score < bestScore || (Double.compare(score, bestScore) == 0 && (bestId == null || e.id().compareTo(bestId) < 0))) {
                bestScore = score;
                bestId = e.id();
            }
        }

        activeCalls.get(bestId).add(new ActiveCall(request.requestId(), request.timeS(), request.src(), request.dst(), false));
        ElevatorState st = states.get(bestId);
        if (sweepDirections.getOrDefault(bestId, 0) == 0) {
            int dir = Integer.compare(request.src(), st.floor());
            if (dir == 0) dir = request.direction();
            sweepDirections.put(bestId, dir);
        }
        return new Response(request.requestId(), bestId);
    }

    /**
     * Proactively repositions idle cars toward the highest-demand uncovered floor(s)
     * estimated by lambda(f_src, t).
     */
    @Override
    public OptionalInt suggestParkingFloor(String elevatorId, double nowS) {
        Elevator spec = specs.get(elevatorId);
        ElevatorState st = states.get(elevatorId);
        if (spec == null || st == null) return OptionalInt.empty();

        // Find highest-lambda reachable floor not already covered by another idle car
        List<Integer> rankedFloors = originRates.entrySet().stream()
                .filter(e -> spec.floors().contains(e.getKey()))
                .sorted(Map.Entry.<Integer, Double>comparingByValue().reversed())
                .map(Map.Entry::getKey)
                .toList();

        if (rankedFloors.isEmpty()) return OptionalInt.empty();

        // Check where other idle cars are parked
        Set<Integer> coveredByOthers = new TreeSet<>();
        for (Map.Entry<String, ElevatorState> entry : states.entrySet()) {
            if (!entry.getKey().equals(elevatorId) && entry.getValue().queue().isEmpty()) {
                coveredByOthers.add(entry.getValue().floor());
            }
        }

        // If lobby dominates (>40% of total rate), park at lobby unless another car is already there and secondary hotspot exists
        int target = rankedFloors.get(0);
        for (int f : rankedFloors) {
            if (!coveredByOthers.contains(f)) {
                target = f;
                break;
            }
        }

        // Only move if at least 2 floors away to avoid pointless micro-moves
        if (Math.abs(target - st.floor()) < 2) {
            return OptionalInt.empty();
        }
        return OptionalInt.of(target);
    }
}

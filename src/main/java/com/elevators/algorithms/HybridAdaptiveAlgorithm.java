package com.elevators.algorithms;

import com.elevators.model.ContractModels.Elevator;
import com.elevators.model.ContractModels.ElevatorState;
import com.elevators.model.ContractModels.Request;
import com.elevators.model.ContractModels.Response;
import com.elevators.model.ContractModels.SimulationConfig;
import com.elevators.model.ContractValidator;
import com.elevators.model.Kinematics;
import com.elevators.model.ModernPhysics;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Deque;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.OptionalInt;
import java.util.Set;
import java.util.TreeSet;

/**
 * Algorithm 5: Hybrid Adaptive Elevator Allocator (Regime-Aware DCS + Dynamic Sectoring + Fleet-Class Routing).
 *
 * Combines the empirical strengths of all four modern strategies:
 * 1. Online Traffic-Regime Detector (Up-Peak, Down-Peak, Lunch Two-Way, Interfloor, Balanced)
 *    over a sliding window of recent calls.
 * 2. Exact Modern-Physics Marginal Cost Core (from Destination Control) with regime-tuned
 *    existing-passenger delay weight (lambda):
 *      - Up-Peak: lower lambda (0.40) + capacity-weighted soft sectoring + coincident-dst grouping
 *        (combines SCAN/LOOK's fast lobby turnaround with Sectoring & DCS stop reduction).
 *      - Lunch / Down-Peak / Interfloor: full marginal-cost DCS (lambda = 0.85..1.00) with
 *        coincident-stop clustering.
 * 3. Realistic Capacity Overflow Modeling: penalizes assigning to a car whose projected pickup
 *    load exceeds maxPersons (preventing full-car retry cascades).
 * 4. Heterogeneous Fleet-Class Routing: leverages exact S-curve kinematics + gentle capacity-tier
 *    specialization so small quick cars handle agile/express trips while large capacity cars
 *    absorb heavy lobby batches.
 */
public class HybridAdaptiveAlgorithm implements ElevatorAllocator {

    private static final double AVG_PASSENGER_KG = 75.0;
    private static final int REGIME_WINDOW = 25;

    public enum TrafficRegime {
        UP_PEAK,
        DOWN_PEAK,
        LUNCH_TWO_WAY,
        INTERFLOOR,
        BALANCED
    }

    private static final class ActivePassenger {
        final String requestId;
        final double arrivalTimeS;
        final int src;
        final int dst;
        boolean boarded;

        ActivePassenger(String requestId, double arrivalTimeS, int src, int dst, boolean boarded) {
            this.requestId = requestId;
            this.arrivalTimeS = arrivalTimeS;
            this.src = src;
            this.dst = dst;
            this.boarded = boarded;
        }

        ActivePassenger copy() {
            return new ActivePassenger(requestId, arrivalTimeS, src, dst, boarded);
        }
    }

    private final ModernPhysics physics;
    private SimulationConfig config;
    private int lobbyFloor = 0;
    private int minBuildingFloor = 0;
    private int maxBuildingFloor = 1;
    private boolean heterogeneousFleet = false;
    private double avgCapacity = 13.0;
    private double avgSpeed = 0.75;

    private final Map<String, Elevator> specs = new LinkedHashMap<>();
    private final Map<String, ElevatorState> states = new LinkedHashMap<>();
    private final Map<String, Integer> sweepDirections = new LinkedHashMap<>();
    private final Map<String, List<ActivePassenger>> activePassengers = new LinkedHashMap<>();
    private final Map<String, int[]> dynamicSectors = new LinkedHashMap<>();
    private final Deque<Integer> recentCallTypes = new ArrayDeque<>();
    private final Map<Integer, Double> originRates = new HashMap<>();
    private double lastRateDecayS = 0.0;

    public HybridAdaptiveAlgorithm() {
        this(ModernPhysics.MODERN_OFFICE);
    }

    public HybridAdaptiveAlgorithm(ModernPhysics physics) {
        this.physics = physics != null ? physics : ModernPhysics.LEGACY_CONTRACT;
    }

    @Override
    public String getName() {
        return "Hybrid Adaptive (Regime-Aware DCS)";
    }

    @Override
    public void initialize(SimulationConfig config) {
        ContractValidator.validateConfig(config);
        this.config = config;
        this.specs.clear();
        this.states.clear();
        this.sweepDirections.clear();
        this.activePassengers.clear();
        this.dynamicSectors.clear();
        this.recentCallTypes.clear();
        this.originRates.clear();
        this.lastRateDecayS = 0.0;

        Set<Integer> bFloors = config.building().floors().toSortedSet();
        this.minBuildingFloor = bFloors.stream().mapToInt(Integer::intValue).min().orElse(0);
        this.maxBuildingFloor = bFloors.stream().mapToInt(Integer::intValue).max().orElse(1);
        this.lobbyFloor = (config.building().metadata() != null && config.building().metadata().lobbyFloor() != null)
                ? config.building().metadata().lobbyFloor()
                : minBuildingFloor;
        for (int f : bFloors) {
            originRates.put(f, f == lobbyFloor ? 1.5 : 0.15);
        }

        int minCap = Integer.MAX_VALUE, maxCap = Integer.MIN_VALUE;
        double minSpd = Double.POSITIVE_INFINITY, maxSpd = Double.NEGATIVE_INFINITY;
        double sumCap = 0.0, sumSpd = 0.0;

        for (Elevator e : config.building().elevators()) {
            specs.put(e.id(), e);
            states.put(e.id(), ElevatorState.initial(e));
            sweepDirections.put(e.id(), 0);
            activePassengers.put(e.id(), new ArrayList<>());

            minCap = Math.min(minCap, e.maxPersons());
            maxCap = Math.max(maxCap, e.maxPersons());
            minSpd = Math.min(minSpd, e.maxSpeedFloorsPerS());
            maxSpd = Math.max(maxSpd, e.maxSpeedFloorsPerS());
            sumCap += e.maxPersons();
            sumSpd += e.maxSpeedFloorsPerS();
        }

        int n = config.building().elevators().size();
        this.avgCapacity = sumCap / Math.max(1, n);
        this.avgSpeed = sumSpd / Math.max(1, n);
        this.heterogeneousFleet = (n >= 2) && (
                (maxCap >= minCap * 1.35) || (maxSpd >= minSpd * 1.20)
        );

        buildCapacityWeightedSectors();
    }

    private void buildCapacityWeightedSectors() {
        List<Integer> upperFloors = new ArrayList<>();
        for (int f : config.building().floors().toSortedSet()) {
            if (f != lobbyFloor) {
                upperFloors.add(f);
            }
        }
        if (upperFloors.isEmpty()) return;

        List<Elevator> fullRangeCars = new ArrayList<>();
        for (Elevator e : specs.values()) {
            Set<Integer> eFloors = e.floors().toSortedSet();
            if (eFloors.size() >= upperFloors.size() * 0.8) {
                fullRangeCars.add(e);
            } else {
                int lo = eFloors.stream().filter(f -> f != lobbyFloor).mapToInt(Integer::intValue).min().orElse(lobbyFloor);
                int hi = eFloors.stream().filter(f -> f != lobbyFloor).mapToInt(Integer::intValue).max().orElse(lobbyFloor);
                dynamicSectors.put(e.id(), new int[]{lo, hi});
            }
        }

        if (fullRangeCars.isEmpty()) return;
        // Slower/larger cars serve lower-to-mid floors; faster/smaller cars serve higher floors where speed dominates
        fullRangeCars.sort(Comparator.comparingDouble(Elevator::maxSpeedFloorsPerS)
                .thenComparing(Comparator.comparingInt(Elevator::maxPersons).reversed()));

        double totalCap = fullRangeCars.stream().mapToDouble(Elevator::maxPersons).sum();
        int cursor = 0;
        for (int i = 0; i < fullRangeCars.size(); i++) {
            Elevator e = fullRangeCars.get(i);
            int share = (i == fullRangeCars.size() - 1)
                    ? (upperFloors.size() - cursor)
                    : Math.max(1, (int) Math.round(upperFloors.size() * (e.maxPersons() / totalCap)));
            int end = Math.min(upperFloors.size() - 1, cursor + share - 1);
            if (cursor <= end) {
                dynamicSectors.put(e.id(), new int[]{upperFloors.get(cursor), upperFloors.get(end)});
            } else {
                dynamicSectors.put(e.id(), new int[]{upperFloors.get(0), upperFloors.get(upperFloors.size() - 1)});
            }
            cursor = Math.min(upperFloors.size() - 1, end + 1);
        }
    }

    @Override
    public void onStateUpdate(ElevatorState state) {
        Objects.requireNonNull(state, "state must not be null");
        if (!specs.containsKey(state.elevatorId())) {
            return;
        }
        states.put(state.elevatorId(), state);

        List<Integer> queue = state.queue();
        if (queue.isEmpty()) {
            sweepDirections.put(state.elevatorId(), 0);
            if (state.persons() == null || state.persons() == 0) {
                activePassengers.get(state.elevatorId()).clear();
            }
        } else {
            int dir = Integer.compare(queue.get(0), state.floor());
            if (dir != 0) {
                sweepDirections.put(state.elevatorId(), dir);
            }
            Set<Integer> queueSet = new TreeSet<>(queue);
            List<ActivePassenger> list = activePassengers.get(state.elevatorId());
            list.removeIf(p -> {
                if (!p.boarded && (!queueSet.contains(p.src) || p.src == state.floor())) {
                    p.boarded = true;
                }
                return p.boarded && !queueSet.contains(p.dst);
            });
        }
    }

    private void recordCallType(Request req) {
        double dt = Math.max(0.0, req.timeS() - lastRateDecayS);
        if (dt > 0.0) {
            double decay = Math.exp(-0.008 * dt);
            for (Map.Entry<Integer, Double> e : originRates.entrySet()) {
                e.setValue(Math.max(0.05, e.getValue() * decay));
            }
            lastRateDecayS = req.timeS();
        }
        originRates.merge(req.src(), 1.0, Double::sum);

        int type;
        if (req.src() == lobbyFloor) {
            type = 0;
        } else if (req.dst() == lobbyFloor) {
            type = 1;
        } else {
            type = 2;
        }
        recentCallTypes.addLast(type);
        while (recentCallTypes.size() > REGIME_WINDOW) {
            recentCallTypes.removeFirst();
        }
    }

    public TrafficRegime detectRegime() {
        if (recentCallTypes.size() < 6) {
            return TrafficRegime.BALANCED;
        }
        int in = 0, out = 0, inter = 0;
        for (int t : recentCallTypes) {
            if (t == 0) in++;
            else if (t == 1) out++;
            else inter++;
        }
        double n = recentCallTypes.size();
        double pIn = in / n;
        double pOut = out / n;
        double pInter = inter / n;

        if (pIn >= 0.65) return TrafficRegime.UP_PEAK;
        if (pOut >= 0.50) return TrafficRegime.DOWN_PEAK;
        if (pInter >= 0.45) return TrafficRegime.INTERFLOOR;
        if (pIn >= 0.25 && pOut >= 0.25) return TrafficRegime.LUNCH_TWO_WAY;
        return TrafficRegime.BALANCED;
    }

    @Override
    public Response allocate(Request request) {
        ContractValidator.validateRequest(request, config);
        recordCallType(request);
        TrafficRegime regime = detectRegime();

        List<Elevator> eligible = new ArrayList<>();
        List<Elevator> reachable = new ArrayList<>();

        for (Elevator e : specs.values()) {
            if (!e.serves(request.src(), request.dst())) {
                continue;
            }
            reachable.add(e);
            if (hasCapacity(e, states.get(e.id()))) {
                eligible.add(e);
            }
        }

        List<Elevator> candidates = eligible.isEmpty() ? reachable : eligible;
        if (candidates.isEmpty()) {
            throw new IllegalStateException("No elevator serves (" + request.src() + " -> " + request.dst() + ")");
        }

        String bestId = null;
        double bestScore = Double.POSITIVE_INFINITY;

        for (Elevator e : candidates) {
            double score = evaluateCandidate(e, states.get(e.id()), request, regime);
            if (score < bestScore || (Double.compare(score, bestScore) == 0
                    && (bestId == null || e.id().compareTo(bestId) < 0))) {
                bestScore = score;
                bestId = e.id();
            }
        }

        activePassengers.get(bestId).add(
                new ActivePassenger(request.requestId(), request.timeS(), request.src(), request.dst(), false));
        ElevatorState chosenSt = states.get(bestId);
        if (sweepDirections.getOrDefault(bestId, 0) == 0) {
            int dir = Integer.compare(request.src(), chosenSt.floor());
            if (dir == 0) {
                dir = request.direction();
            }
            sweepDirections.put(bestId, dir);
        }
        return new Response(request.requestId(), bestId);
    }

    private double evaluateCandidate(Elevator spec, ElevatorState state, Request req, TrafficRegime regime) {
        int curFloor = state.floor();
        int curDir = sweepDirections.getOrDefault(spec.id(), 0);
        List<ActivePassenger> existing = activePassengers.get(spec.id());

        // 1. Baseline timeline BEFORE adding the new request
        SimResult before = simulateSchedule(spec, curFloor, curDir, existing, req.timeS());

        // 2. Timeline AFTER adding the new request
        List<ActivePassenger> withNew = new ArrayList<>(existing.size() + 1);
        for (ActivePassenger p : existing) {
            withNew.add(p.copy());
        }
        withNew.add(new ActivePassenger(req.requestId(), req.timeS(), req.src(), req.dst(), false));
        SimResult after = simulateSchedule(spec, curFloor, curDir, withNew, req.timeS());

        double newTotal = after.dropoffTimes.getOrDefault(req.requestId(), req.timeS()) - req.timeS();

        double existingDelay = 0.0;
        for (ActivePassenger p : existing) {
            double tBefore = before.dropoffTimes.getOrDefault(p.requestId, req.timeS());
            double tAfter = after.dropoffTimes.getOrDefault(p.requestId, req.timeS());
            existingDelay += Math.max(0.0, tAfter - tBefore);
        }

        // Regime-adaptive marginal weight:
        // - In Up-Peak (heavy lobby surge): lambda = 0.15 blends SCAN/LOOK's ultra-fast lobby turnaround
        //   with Sectoring's vertical zoning and DCS's same-destination grouping!
        // - In Lunch / Down-Peak / Interfloor / Balanced: full DCS marginal cost (lambda = 1.0)
        //   minimizes system-wide stops and total journey time.
        double lambda = switch (regime) {
            case UP_PEAK -> 0.15;
            case DOWN_PEAK -> 0.95;
            case LUNCH_TWO_WAY -> 1.00;
            case INTERFLOOR -> 1.00;
            case BALANCED -> 1.00;
        };

        double score = newTotal + lambda * existingDelay;

        // 3. Coincident-stop clustering bonus (zero extra door/accel overhead)
        boolean sameDst = false;
        boolean adjacentDst = false;
        for (ActivePassenger p : existing) {
            if (p.dst == req.dst()) sameDst = true;
            else if (Math.abs(p.dst - req.dst()) == 1) adjacentDst = true;
        }
        if (sameDst) {
            score -= (regime == TrafficRegime.UP_PEAK) ? 3.0 : 1.5;
        } else if (adjacentDst) {
            score -= 0.6;
        }

        // 4. Soft Dynamic Sectoring in Up-Peak (partitions upper floors cleanly across cars)
        int[] sector = dynamicSectors.get(spec.id());
        if (regime == TrafficRegime.UP_PEAK && req.src() == lobbyFloor && sector != null) {
            if (req.dst() >= sector[0] && req.dst() <= sector[1]) {
                score -= 5.0;
            }
        }

        // 5. Realistic lobby-batch capacity guard (only when waiting at lobby itself exceeds car capacity)
        if (req.src() == lobbyFloor) {
            int waitingAtLobby = 0;
            for (ActivePassenger p : existing) {
                if (!p.boarded && p.src == lobbyFloor) {
                    waitingAtLobby++;
                }
            }
            if (waitingAtLobby >= spec.maxPersons()) {
                score += 18.0 + (waitingAtLobby - spec.maxPersons()) * 5.0;
            }
        }

        // 6. Gentle Heterogeneous Fleet-Class Specialization
        if (heterogeneousFleet) {
            double capRatio = spec.maxPersons() / avgCapacity;
            double speedRatio = spec.maxSpeedFloorsPerS() / avgSpeed;
            int tripDist = Math.abs(req.dst() - req.src());
            int buildingSpan = Math.max(1, maxBuildingFloor - minBuildingFloor);

            if (regime == TrafficRegime.INTERFLOOR && speedRatio > 1.15 && tripDist >= buildingSpan * 0.35) {
                score -= 2.0;
            } else if ((regime == TrafficRegime.UP_PEAK || regime == TrafficRegime.DOWN_PEAK)
                    && (req.src() == lobbyFloor || req.dst() == lobbyFloor)) {
                if (tripDist >= buildingSpan * 0.55 && speedRatio > 1.15) {
                    score -= 2.0;
                } else if (tripDist < buildingSpan * 0.55 && capRatio > 1.25) {
                    score -= 2.0;
                }
            }
        }

        return score;
    }

    private record SimResult(Map<String, Double> pickupTimes, Map<String, Double> dropoffTimes) {}

    private SimResult simulateSchedule(Elevator spec, int startFloor, int startDir,
                                       List<ActivePassenger> passengers, double nowS) {
        List<ActivePassenger> simPax = new ArrayList<>(passengers.size());
        for (ActivePassenger p : passengers) {
            simPax.add(p.copy());
        }

        Map<String, Double> pickupTimes = new HashMap<>();
        Map<String, Double> dropoffTimes = new HashMap<>();

        int cur = startFloor;
        int dir = startDir;
        double t = nowS;

        int safetyLimit = simPax.size() * 2 + 8;
        int steps = 0;

        while (steps++ < safetyLimit) {
            TreeSet<Integer> pendingFloors = new TreeSet<>();
            for (ActivePassenger p : simPax) {
                if (!p.boarded) {
                    pendingFloors.add(p.src);
                } else if (!dropoffTimes.containsKey(p.requestId)) {
                    pendingFloors.add(p.dst);
                }
            }
            if (pendingFloors.isEmpty()) {
                break;
            }

            if (dir == 0) {
                final int curFloorRef = cur;
                int nearest = pendingFloors.stream()
                        .min(Comparator.comparingInt((Integer f) -> Math.abs(f - curFloorRef))
                                .thenComparingInt(Integer::intValue))
                        .orElse(cur);
                dir = Integer.compare(nearest, cur);
                if (dir == 0) dir = 1;
            }

            Integer nextStop = null;
            if (dir > 0) {
                nextStop = pendingFloors.ceiling(cur);
                if (nextStop == null) {
                    dir = -1;
                    nextStop = pendingFloors.floor(cur);
                }
            } else {
                nextStop = pendingFloors.floor(cur);
                if (nextStop == null) {
                    dir = 1;
                    nextStop = pendingFloors.ceiling(cur);
                }
            }
            if (nextStop == null) {
                break;
            }

            boolean moved = (nextStop != cur);
            if (moved) {
                t += Kinematics.travelTime(cur, nextStop, spec, physics);
            }
            cur = nextStop;

            double openS = physics.effectiveDoorOpenS(spec.doorOpenS(), moved);
            double tOpen = t + openS;

            int alighted = 0;
            int boarded = 0;
            for (ActivePassenger p : simPax) {
                if (p.boarded && !dropoffTimes.containsKey(p.requestId) && p.dst == cur) {
                    dropoffTimes.put(p.requestId, tOpen);
                    alighted++;
                }
            }
            for (ActivePassenger p : simPax) {
                if (!p.boarded && p.src == cur) {
                    p.boarded = true;
                    pickupTimes.put(p.requestId, tOpen);
                    boarded++;
                }
            }

            double stopTotal = Kinematics.nominalStopDuration(spec, boarded, alighted, physics);
            if (!moved && physics.enabled() && physics.doorPreOpeningEnabled()) {
                stopTotal += (spec.doorOpenS() - openS);
            }
            t += stopTotal;
        }

        return new SimResult(pickupTimes, dropoffTimes);
    }

    @Override
    public OptionalInt suggestParkingFloor(String elevatorId, double nowS) {
        Elevator spec = specs.get(elevatorId);
        ElevatorState st = states.get(elevatorId);
        if (spec == null || st == null) return OptionalInt.empty();

        TrafficRegime regime = detectRegime();
        int target;
        if (regime == TrafficRegime.UP_PEAK && spec.floors().contains(lobbyFloor)) {
            target = lobbyFloor;
        } else {
            // Park at highest-lambda reachable floor not already covered by another idle car
            Set<Integer> covered = new TreeSet<>();
            for (Map.Entry<String, ElevatorState> entry : states.entrySet()) {
                if (!entry.getKey().equals(elevatorId) && entry.getValue().queue().isEmpty()) {
                    covered.add(entry.getValue().floor());
                }
            }
            target = originRates.entrySet().stream()
                    .filter(e -> spec.floors().contains(e.getKey()) && !covered.contains(e.getKey()))
                    .max(Map.Entry.comparingByValue())
                    .map(Map.Entry::getKey)
                    .orElse(st.floor());
        }
        return (Math.abs(target - st.floor()) >= 2) ? OptionalInt.of(target) : OptionalInt.empty();
    }

    private boolean hasCapacity(Elevator spec, ElevatorState state) {
        int persons = state.persons() != null ? state.persons() : 0;
        double loadKg = state.loadKg() != null ? state.loadKg() : persons * AVG_PASSENGER_KG;
        if (persons >= spec.maxPersons()) {
            return false;
        }
        return (loadKg + AVG_PASSENGER_KG) <= spec.maxWeightKg();
    }
}

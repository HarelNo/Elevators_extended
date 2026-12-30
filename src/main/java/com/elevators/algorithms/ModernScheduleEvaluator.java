package com.elevators.algorithms;

import com.elevators.model.ContractModels.Elevator;
import com.elevators.model.ContractModels.ElevatorState;
import com.elevators.model.Kinematics;
import com.elevators.model.ModernPhysics;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;

/**
 * Shared modern-physics kinematic schedule evaluator used by the 4 modern strategies
 * (Rolling-Horizon MPC, Predictive/Stochastic, Exact Branch-and-Bound, Deep RL)
 * and the Hybrid Adaptive strategy.
 */
final class ModernScheduleEvaluator {

    static final double AVG_PASSENGER_KG = 75.0;

    private ModernScheduleEvaluator() {}

    static final class ActiveCall {
        final String requestId;
        final double arrivalTimeS;
        final int src;
        final int dst;
        boolean boarded;

        ActiveCall(String requestId, double arrivalTimeS, int src, int dst, boolean boarded) {
            this.requestId = requestId;
            this.arrivalTimeS = arrivalTimeS;
            this.src = src;
            this.dst = dst;
            this.boarded = boarded;
        }

        ActiveCall copy() {
            return new ActiveCall(requestId, arrivalTimeS, src, dst, boarded);
        }
    }

    record CarEval(double totalSystemTimeS, double totalWaitTimeS, int stops,
                   Map<String, Double> pickupTimes, Map<String, Double> dropoffTimes) {}

    /**
     * Simulates a single car serving {@code calls} in directional LOOK order under {@code physics},
     * returning total passenger journey time (sum of dropoff - arrival), wait time, and stops.
     */
    static CarEval evaluateCar(Elevator spec, int startFloor, int startDir,
                               List<ActiveCall> calls, double nowS, ModernPhysics physics) {
        if (calls.isEmpty()) {
            return new CarEval(0.0, 0.0, 0, Map.of(), Map.of());
        }
        List<ActiveCall> sim = new ArrayList<>(calls.size());
        for (ActiveCall c : calls) {
            sim.add(c.copy());
        }

        Map<String, Double> pickups = new HashMap<>(sim.size() * 2);
        Map<String, Double> dropoffs = new HashMap<>(sim.size() * 2);

        int cur = startFloor;
        int dir = startDir;
        double t = nowS;
        int stops = 0;

        int maxSteps = sim.size() * 2 + 6;
        for (int step = 0; step < maxSteps; step++) {
            TreeSet<Integer> pending = new TreeSet<>();
            for (ActiveCall c : sim) {
                if (!c.boarded) {
                    pending.add(c.src);
                } else if (!dropoffs.containsKey(c.requestId)) {
                    pending.add(c.dst);
                }
            }
            if (pending.isEmpty()) break;

            if (dir == 0) {
                final int curRef = cur;
                int nearest = pending.stream()
                        .min(Comparator.comparingInt((Integer f) -> Math.abs(f - curRef))
                                .thenComparingInt(Integer::intValue))
                        .orElse(cur);
                dir = Integer.compare(nearest, cur);
                if (dir == 0) dir = 1;
            }

            Integer next = (dir > 0) ? pending.ceiling(cur) : pending.floor(cur);
            if (next == null) {
                dir = -dir;
                next = (dir > 0) ? pending.ceiling(cur) : pending.floor(cur);
            }
            if (next == null) break;

            boolean moved = (next != cur);
            if (moved) {
                t += Kinematics.travelTime(cur, next, spec, physics);
            }
            cur = next;
            stops++;

            double openS = physics.effectiveDoorOpenS(spec.doorOpenS(), moved);
            double tOpen = t + openS;

            int alighted = 0;
            int boarded = 0;
            for (ActiveCall c : sim) {
                if (c.boarded && !dropoffs.containsKey(c.requestId) && c.dst == cur) {
                    dropoffs.put(c.requestId, tOpen);
                    alighted++;
                }
            }
            for (ActiveCall c : sim) {
                if (!c.boarded && c.src == cur) {
                    c.boarded = true;
                    pickups.put(c.requestId, tOpen);
                    boarded++;
                }
            }

            double stopTotal = Kinematics.nominalStopDuration(spec, boarded, alighted, physics);
            if (!moved && physics.enabled() && physics.doorPreOpeningEnabled()) {
                stopTotal += (spec.doorOpenS() - openS);
            }
            t += stopTotal;
        }

        double totalSys = 0.0;
        double totalWait = 0.0;
        for (ActiveCall c : sim) {
            double td = dropoffs.getOrDefault(c.requestId, t);
            double tp = pickups.getOrDefault(c.requestId, c.arrivalTimeS);
            totalSys += Math.max(0.0, td - c.arrivalTimeS);
            totalWait += Math.max(0.0, tp - c.arrivalTimeS);
        }
        return new CarEval(totalSys, totalWait, stops, pickups, dropoffs);
    }

    static boolean hasCapacity(Elevator spec, ElevatorState state) {
        int persons = state.persons() != null ? state.persons() : 0;
        double loadKg = state.loadKg() != null ? state.loadKg() : persons * AVG_PASSENGER_KG;
        return persons < spec.maxPersons() && (loadKg + AVG_PASSENGER_KG) <= spec.maxWeightKg();
    }
}

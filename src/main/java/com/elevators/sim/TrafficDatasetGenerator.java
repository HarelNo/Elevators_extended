package com.elevators.sim;

import com.elevators.model.ContractModels.Building;
import com.elevators.model.ContractModels.Elevator;
import com.elevators.model.ContractModels.Request;
import com.elevators.model.ContractModels.SimulationConfig;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Random;
import java.util.Set;

/**
 * Generates deterministic passenger traffic workloads following published industry standards:
 * - ISO 8100-32:2020 Annex E (Morning Up-Peak, Midday Lunch Two-Way Peak, Evening Down-Peak)
 * - Siikonen / CIBSE Guide D Full-Day Office Demand Curve (time-varying non-homogeneous Poisson)
 * - Heavy Interfloor (corporate campus / multi-floor collaboration)
 * - Clustered Burst Arrivals (transit/meeting-end lobby & floor bursts)
 */
public final class TrafficDatasetGenerator {

    private TrafficDatasetGenerator() {}

    public enum TrafficScenario {
        ISO_UP_PEAK(
                "iso_up_peak",
                "ISO 8100-32 Morning Up-Peak",
                "85% Incoming / 10% Outgoing / 5% Interfloor (Poisson arrival surge at 12% pop/5min)",
                0.85, 0.10, 0.05, 600.0, 220
        ),
        ISO_LUNCH_PEAK(
                "iso_lunch_peak",
                "ISO 8100-32 Midday Lunch Peak",
                "40% Incoming / 40% Outgoing / 20% Interfloor (Heavy two-way traffic at 12% pop/5min)",
                0.40, 0.40, 0.20, 600.0, 220
        ),
        ISO_DOWN_PEAK(
                "iso_down_peak",
                "ISO 8100-32 Evening Down-Peak",
                "20% Incoming / 60% Outgoing / 20% Interfloor (End-of-day departure rush at 13% pop/5min)",
                0.20, 0.60, 0.20, 600.0, 240
        ),
        SIIKONEN_FULL_DAY(
                "siikonen_full_day",
                "Siikonen Full-Day Office Curve",
                "5-phase non-homogeneous Poisson cycle: Up-Peak -> Interfloor -> Lunch -> Interfloor -> Down-Peak",
                0.42, 0.32, 0.26, 1500.0, 480
        ),
        CIBSE_INTERFLOOR(
                "cibse_interfloor",
                "CIBSE Heavy Interfloor",
                "15% Incoming / 15% Outgoing / 70% Interfloor (High-frequency floor-to-floor movement)",
                0.15, 0.15, 0.70, 600.0, 200
        ),
        CIBSE_BURST_LOBBY(
                "cibse_burst_lobby",
                "Clustered Transit / Meeting Bursts",
                "Batched arrivals (groups of 3-8 pax arriving together) simulating commuter trains & meetings",
                0.55, 0.30, 0.15, 600.0, 240
        );

        public final String id;
        public final String title;
        public final String description;
        public final double incomingPct;
        public final double outgoingPct;
        public final double interfloorPct;
        public final double durationS;
        public final int targetPassengers;

        TrafficScenario(String id, String title, String description,
                        double incomingPct, double outgoingPct, double interfloorPct,
                        double durationS, int targetPassengers) {
            this.id = id;
            this.title = title;
            this.description = description;
            this.incomingPct = incomingPct;
            this.outgoingPct = outgoingPct;
            this.interfloorPct = interfloorPct;
            this.durationS = durationS;
            this.targetPassengers = targetPassengers;
        }

        public static TrafficScenario fromId(String id) {
            if (id == null) return SIIKONEN_FULL_DAY;
            for (TrafficScenario s : values()) {
                if (s.id.equalsIgnoreCase(id.trim()) || s.name().equalsIgnoreCase(id.trim())) {
                    return s;
                }
            }
            throw new IllegalArgumentException("Unknown traffic scenario: " + id);
        }
    }

    /**
     * Generates a deterministic, valid list of Requests for the given config and ISO/CIBSE scenario.
     */
    public static List<Request> generate(SimulationConfig config, TrafficScenario scenario) {
        return generate(config, scenario, scenario.targetPassengers, scenario.durationS);
    }

    public static List<Request> generate(SimulationConfig config, TrafficScenario scenario,
                                         int targetCount, double durationS) {
        Building building = config.building();
        Random rng = new Random(config.seed() * 1009L + scenario.ordinal() * 97L + 17L);

        Set<Integer> allFloorsSet = building.floors().toSortedSet();
        List<Integer> allFloors = new ArrayList<>(allFloorsSet);
        int lobby = (building.metadata() != null && building.metadata().lobbyFloor() != null)
                ? building.metadata().lobbyFloor()
                : allFloors.get(0);

        // Precompute valid reachable pairs
        List<int[]> incomingPairs = new ArrayList<>();
        List<int[]> outgoingPairs = new ArrayList<>();
        List<int[]> interfloorPairs = new ArrayList<>();
        List<int[]> allReachablePairs = new ArrayList<>();

        for (int src : allFloors) {
            for (int dst : allFloors) {
                if (src == dst) continue;
                if (!isReachable(building, src, dst)) continue;
                int[] pair = new int[]{src, dst};
                allReachablePairs.add(pair);
                if (src == lobby) {
                    incomingPairs.add(pair);
                } else if (dst == lobby) {
                    outgoingPairs.add(pair);
                } else {
                    interfloorPairs.add(pair);
                }
            }
        }
        if (allReachablePairs.isEmpty()) {
            throw new IllegalStateException("No reachable (src, dst) pairs in building " + building.name());
        }

        List<double[]> rawEvents = new ArrayList<>(); // [timeS, incomingPct, outgoingPct]

        if (scenario == TrafficScenario.SIIKONEN_FULL_DAY) {
            // 5 distinct phases across durationS matching Siikonen's published office building curve
            double phaseLen = durationS / 5.0;
            // Relative intensity weights: Up-Peak(1.35), Mid-AM(0.65), Lunch(1.25), Mid-PM(0.65), Down-Peak(1.40)
            double[][] phases = {
                    {0.0,            phaseLen,       0.85, 0.10, 1.35}, // Morning Up-Peak
                    {phaseLen,       2 * phaseLen,   0.25, 0.25, 0.65}, // Mid-Morning Interfloor
                    {2 * phaseLen,   3 * phaseLen,   0.40, 0.40, 1.25}, // Midday Lunch Peak
                    {3 * phaseLen,   4 * phaseLen,   0.25, 0.25, 0.65}, // Afternoon Interfloor
                    {4 * phaseLen,   5 * phaseLen,   0.20, 0.60, 1.40}  // Evening Down-Peak
            };
            double weightSum = 0.0;
            for (double[] p : phases) weightSum += p[4];

            int assigned = 0;
            for (int pi = 0; pi < phases.length; pi++) {
                double[] p = phases[pi];
                int phaseCount = (pi == phases.length - 1)
                        ? Math.max(1, targetCount - assigned)
                        : Math.max(1, (int) Math.round(targetCount * (p[4] / weightSum)));
                assigned += phaseCount;
                List<Double> times = generatePoissonTimes(rng, p[0], p[1], phaseCount);
                for (double t : times) {
                    rawEvents.add(new double[]{t, p[2], p[3]});
                }
            }
        } else if (scenario == TrafficScenario.CIBSE_BURST_LOBBY) {
            // Clustered burst arrivals: groups of 3-8 people arriving within 0.5-3.0s of each other
            int remaining = targetCount;
            int numBursts = Math.max(10, targetCount / 5);
            List<Double> burstCenters = generatePoissonTimes(rng, 2.0, durationS - 5.0, numBursts);
            for (int b = 0; b < burstCenters.size() && remaining > 0; b++) {
                int groupSize = (b == burstCenters.size() - 1)
                        ? remaining
                        : Math.min(remaining, 3 + rng.nextInt(6));
                double center = burstCenters.get(b);
                for (int k = 0; k < groupSize; k++) {
                    double t = Math.max(0.0, Math.min(durationS, center + rng.nextDouble() * 3.0));
                    rawEvents.add(new double[]{t, scenario.incomingPct, scenario.outgoingPct});
                }
                remaining -= groupSize;
            }
        } else {
            List<Double> times = generatePoissonTimes(rng, 0.0, durationS, targetCount);
            for (double t : times) {
                rawEvents.add(new double[]{t, scenario.incomingPct, scenario.outgoingPct});
            }
        }

        rawEvents.sort(Comparator.comparingDouble(a -> a[0]));

        List<Request> requests = new ArrayList<>(rawEvents.size());
        for (int i = 0; i < rawEvents.size(); i++) {
            double t = Math.round(rawEvents.get(i)[0] * 100.0) / 100.0;
            double pIn = rawEvents.get(i)[1];
            double pOut = rawEvents.get(i)[2];
            double u = rng.nextDouble();

            int[] pair;
            if (u < pIn && !incomingPairs.isEmpty()) {
                pair = incomingPairs.get(rng.nextInt(incomingPairs.size()));
            } else if (u < pIn + pOut && !outgoingPairs.isEmpty()) {
                pair = outgoingPairs.get(rng.nextInt(outgoingPairs.size()));
            } else if (!interfloorPairs.isEmpty()) {
                pair = interfloorPairs.get(rng.nextInt(interfloorPairs.size()));
            } else {
                pair = allReachablePairs.get(rng.nextInt(allReachablePairs.size()));
            }

            requests.add(new Request("P" + (i + 1), t, pair[0], pair[1]));
        }

        return requests;
    }

    /**
     * Generates exactly {@code count} Poisson-distributed arrival timestamps over [startS, endS]
     * using exponential inter-arrival times normalized to the window (exact conditional Poisson process).
     */
    private static List<Double> generatePoissonTimes(Random rng, double startS, double endS, int count) {
        List<Double> times = new ArrayList<>(count);
        if (count <= 0) return times;
        double span = Math.max(1.0, endS - startS);
        // Conditional on N(T) = count, arrival times of a homogeneous Poisson process are i.i.d. Uniform(startS, endS)
        for (int i = 0; i < count; i++) {
            times.add(startS + rng.nextDouble() * span);
        }
        times.sort(Double::compareTo);
        return times;
    }

    private static boolean isReachable(Building building, int src, int dst) {
        for (Elevator e : building.elevators()) {
            if (e.serves(src, dst)) {
                return true;
            }
        }
        return false;
    }
}

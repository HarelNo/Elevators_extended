package com.elevators.sim;

import com.elevators.algorithms.BranchAndBoundAlgorithm;
import com.elevators.algorithms.ElevatorAllocator;
import com.elevators.algorithms.HybridAdaptiveAlgorithm;
import com.elevators.algorithms.PredictiveStochasticAlgorithm;
import com.elevators.algorithms.ReinforcementLearningAlgorithm;
import com.elevators.algorithms.RollingHorizonMpcAlgorithm;
import com.elevators.model.ContractModels.Request;
import com.elevators.model.ContractModels.SimulationConfig;
import com.elevators.model.ModernPhysics;
import com.elevators.sim.BuildingSimulator.ContractJsonParser;
import com.elevators.sim.BuildingSimulator.RunSummary;
import com.elevators.sim.BuildingSimulator.SimulationEngine;
import com.elevators.sim.TrafficDatasetGenerator.TrafficScenario;

import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Runs the comprehensive ISO 8100-32 / Siikonen benchmark suite across:
 * 1) All 5 algorithms (4 modern baselines + Hybrid Adaptive)
 * 2) All 6 published-standard traffic scenarios
 * 3) All 3 fleet architectures (3 Standard vs 2 Small Quick + 1 Large Capacity vs 2 Standard + 1 Express)
 * 4) Door pre-opening A/B physics comparison (EN 81-20 ADO on vs off)
 *
 * Outputs:
 * - Console summary tables
 * - web/benchmark_data.json (consumed by the Modern Web Dashboard)
 * - data/benchmark_study_report.md (structured Markdown report)
 */
public final class BenchmarkSuiteRunner {

    public record FleetSpec(String id, String label, String configPath, String description) {}

    public record AlgoEntry(String key, String label) {
        public ElevatorAllocator create(ModernPhysics physics) {
            return switch (key) {
                case "mpc" -> new RollingHorizonMpcAlgorithm(physics);
                case "predictive" -> new PredictiveStochasticAlgorithm(physics);
                case "bnb" -> new BranchAndBoundAlgorithm(physics);
                case "rl" -> new ReinforcementLearningAlgorithm(physics);
                case "hybrid" -> new HybridAdaptiveAlgorithm(physics);
                default -> throw new IllegalArgumentException("Unknown algo: " + key);
            };
        }
    }

    public static final List<FleetSpec> FLEETS = List.of(
            new FleetSpec("3std", "3 Standard (3x13 pax @ 2.6 m/s)",
                    "config/modern_office_3standard.config.json",
                    "Homogeneous baseline: 39 total capacity, uniform speed (0.75 fl/s), 1100mm doors"),
            new FleetSpec("2quick_1large", "2 Small Quick + 1 Large (2x8 @ 3.5 m/s + 1x21 @ 2.0 m/s)",
                    "config/modern_office_heterogeneous.config.json",
                    "Heterogeneous fleet: 37 total capacity, 2 agile fast cars (1.0 fl/s) + 1 heavy workhorse (0.57 fl/s, 1200mm doors)"),
            new FleetSpec("2std_1express", "2 Standard + 1 High-Zone Express (Floors 0, 10-18)",
                    "config/modern_office_express.config.json",
                    "Zoned express fleet: 39 total capacity, 2 all-floor standard + 1 fast high-zone express (1.05 fl/s)")
    );

    public static final List<AlgoEntry> ALGORITHMS = List.of(
            new AlgoEntry("mpc", "1. Rolling-Horizon MPC"),
            new AlgoEntry("predictive", "2. Predictive / Stochastic"),
            new AlgoEntry("bnb", "3. Exact Branch-and-Bound"),
            new AlgoEntry("rl", "4. Deep RL (Q-Network)"),
            new AlgoEntry("hybrid", "5. Hybrid Adaptive")
    );

    public record BenchmarkResult(
            String fleetId,
            String fleetLabel,
            String scenarioId,
            String scenarioTitle,
            String algoKey,
            String algoLabel,
            RunSummary summary
    ) {}

    public static void main(String[] args) throws Exception {
        int seed = 42;
        if (args.length >= 2 && "--seed".equals(args[0])) {
            seed = Integer.parseInt(args[1]);
        }

        ModernPhysics modernPhysics = ModernPhysics.MODERN_OFFICE;
        List<BenchmarkResult> allResults = new ArrayList<>();

        // Load configs
        Map<String, SimulationConfig> configs = new LinkedHashMap<>();
        for (FleetSpec f : FLEETS) {
            String json = Files.readString(Path.of(f.configPath()), StandardCharsets.UTF_8);
            SimulationConfig cfg = ContractJsonParser.parseSimulationConfig(json);
            configs.put(f.id(), new SimulationConfig(seed, cfg.building()));
        }

        // Generate identical passenger request stream per scenario using the 3-standard building (all floors 0..18 reachable)
        SimulationConfig baseCfg = configs.get("3std");
        Map<TrafficScenario, List<Request>> scenarioRequests = new LinkedHashMap<>();
        for (TrafficScenario sc : TrafficScenario.values()) {
            scenarioRequests.put(sc, TrafficDatasetGenerator.generate(baseCfg, sc));
        }

        System.out.println("================================================================================================================");
        System.out.println("  ISO 8100-32 / CIBSE GUIDE D MODERN ELEVATOR BENCHMARK & HETEROGENEOUS FLEET STUDY (seed=" + seed + ")");
        System.out.println("================================================================================================================");

        for (FleetSpec fleet : FLEETS) {
            SimulationConfig cfg = configs.get(fleet.id());
            System.out.printf(Locale.US, "%n>>> FLEET: %s%n", fleet.label());
            for (TrafficScenario sc : TrafficScenario.values()) {
                List<Request> reqs = scenarioRequests.get(sc);
                System.out.printf(Locale.US, "%n  Scenario: %s (%d pax, %.0fs)%n", sc.title, reqs.size(), sc.durationS);
                System.out.printf(Locale.US, "  %-22s | %8s | %9s | %9s | %9s | %9s | %5s | %7s%n",
                        "Algorithm", "AvgWait", "AvgTravel", "AvgTotal", "P95Total", "MaxTotal", "Stops", "Retries");
                System.out.println("  " + "-".repeat(98));

                for (AlgoEntry algo : ALGORITHMS) {
                    SimulationEngine engine = new SimulationEngine(cfg, reqs, algo.create(modernPhysics), modernPhysics);
                    engine.runToCompletion();
                    RunSummary s = engine.computeSummary();
                    allResults.add(new BenchmarkResult(
                            fleet.id(), fleet.label(), sc.id, sc.title, algo.key(), algo.label(), s));
                    System.out.printf(Locale.US, "  %-22s | %7.2fs | %8.2fs | %8.2fs | %8.2fs | %8.2fs | %5d | %7d%n",
                            algo.label(), s.avgWaitS(), s.avgTravelS(), s.avgTotalS(),
                            s.p95TotalS(), s.maxTotalS(), s.totalStops(), s.fullCarRetries());
                }
            }
        }

        // EN 81-20 Door Pre-Opening A/B Test (on Siikonen Full-Day, 3 Standard, Hybrid Adaptive)
        List<Request> fullDayReqs = scenarioRequests.get(TrafficScenario.SIIKONEN_FULL_DAY);
        SimulationEngine withPreOpen = new SimulationEngine(
                baseCfg, fullDayReqs, new HybridAdaptiveAlgorithm(ModernPhysics.MODERN_OFFICE), ModernPhysics.MODERN_OFFICE);
        withPreOpen.runToCompletion();
        RunSummary adoOn = withPreOpen.computeSummary();

        SimulationEngine noPreOpen = new SimulationEngine(
                baseCfg, fullDayReqs, new HybridAdaptiveAlgorithm(ModernPhysics.MODERN_OFFICE_NO_PREOPEN), ModernPhysics.MODERN_OFFICE_NO_PREOPEN);
        noPreOpen.runToCompletion();
        RunSummary adoOff = noPreOpen.computeSummary();

        System.out.printf(Locale.US, "%n>>> EN 81-20 DOOR PRE-OPENING (ADO) A/B IMPACT (Siikonen Full-Day, 3 Standard, Hybrid Adaptive):%n");
        System.out.printf(Locale.US, "  ADO ON  (-0.5s pre-open): AvgWait=%.2fs | AvgTotal=%.2fs | P95=%.2fs%n",
                adoOn.avgWaitS(), adoOn.avgTotalS(), adoOn.p95TotalS());
        System.out.printf(Locale.US, "  ADO OFF (0.0s pre-open):  AvgWait=%.2fs | AvgTotal=%.2fs | P95=%.2fs%n",
                adoOff.avgWaitS(), adoOff.avgTotalS(), adoOff.p95TotalS());
        System.out.printf(Locale.US, "  Net Improvement from EN 81-20 Door Pre-Opening: -%.2fs AvgTotal (%.1f%%)%n",
                adoOff.avgTotalS() - adoOn.avgTotalS(),
                100.0 * (adoOff.avgTotalS() - adoOn.avgTotalS()) / Math.max(0.01, adoOff.avgTotalS()));

        // Export web/benchmark_data.json
        Path webJsonPath = Path.of("web/benchmark_data.json");
        Files.createDirectories(webJsonPath.getParent());
        Files.writeString(webJsonPath, toJson(seed, allResults, adoOn, adoOff), StandardCharsets.UTF_8);
        System.out.println("\nSaved Web Dashboard dataset -> " + webJsonPath.toAbsolutePath());

        // Export data/benchmark_study_report.md
        Path mdPath = Path.of("data/benchmark_study_report.md");
        Files.createDirectories(mdPath.getParent());
        Files.writeString(mdPath, toMarkdown(seed, allResults, adoOn, adoOff), StandardCharsets.UTF_8);
        System.out.println("Saved Markdown study report -> " + mdPath.toAbsolutePath());
    }

    private static String toJson(int seed, List<BenchmarkResult> results, RunSummary adoOn, RunSummary adoOff) {
        StringBuilder sb = new StringBuilder();
        sb.append("{\n");
        sb.append("  \"seed\": ").append(seed).append(",\n");
        sb.append("  \"physics\": {\n");
        sb.append("    \"standard\": \"ISO 8100-32:2020 / CIBSE Guide D:2020 / EN 81-20\",\n");
        sb.append("    \"floorHeightM\": 3.5,\n");
        sb.append("    \"jerkMS3\": 1.0,\n");
        sb.append("    \"startDelayS\": 0.5,\n");
        sb.append("    \"doorPreOpeningGainS\": 0.5,\n");
        sb.append("    \"doorDwellS\": 1.0,\n");
        sb.append("    \"alightFactor\": 0.85\n");
        sb.append("  },\n");

        sb.append("  \"adoComparison\": {\n");
        sb.append(String.format(Locale.US, "    \"on\": {\"avgWait\": %.2f, \"avgTravel\": %.2f, \"avgTotal\": %.2f, \"p95\": %.2f, \"stops\": %d},\n",
                adoOn.avgWaitS(), adoOn.avgTravelS(), adoOn.avgTotalS(), adoOn.p95TotalS(), adoOn.totalStops()));
        sb.append(String.format(Locale.US, "    \"off\": {\"avgWait\": %.2f, \"avgTravel\": %.2f, \"avgTotal\": %.2f, \"p95\": %.2f, \"stops\": %d}\n",
                adoOff.avgWaitS(), adoOff.avgTravelS(), adoOff.avgTotalS(), adoOff.p95TotalS(), adoOff.totalStops()));
        sb.append("  },\n");

        sb.append("  \"fleets\": [\n");
        for (int i = 0; i < FLEETS.size(); i++) {
            FleetSpec f = FLEETS.get(i);
            sb.append(String.format(Locale.US, "    {\"id\": \"%s\", \"label\": \"%s\", \"description\": \"%s\"}%s\n",
                    esc(f.id()), esc(f.label()), esc(f.description()), (i < FLEETS.size() - 1 ? "," : "")));
        }
        sb.append("  ],\n");

        sb.append("  \"scenarios\": [\n");
        TrafficScenario[] scs = TrafficScenario.values();
        for (int i = 0; i < scs.length; i++) {
            TrafficScenario sc = scs[i];
            sb.append(String.format(Locale.US, "    {\"id\": \"%s\", \"title\": \"%s\", \"description\": \"%s\", \"passengers\": %d, \"durationS\": %.0f}%s\n",
                    esc(sc.id), esc(sc.title), esc(sc.description), sc.targetPassengers, sc.durationS,
                    (i < scs.length - 1 ? "," : "")));
        }
        sb.append("  ],\n");

        sb.append("  \"algorithms\": [\n");
        for (int i = 0; i < ALGORITHMS.size(); i++) {
            AlgoEntry a = ALGORITHMS.get(i);
            sb.append(String.format(Locale.US, "    {\"key\": \"%s\", \"label\": \"%s\"}%s\n",
                    esc(a.key()), esc(a.label()), (i < ALGORITHMS.size() - 1 ? "," : "")));
        }
        sb.append("  ],\n");

        sb.append("  \"results\": [\n");
        for (int i = 0; i < results.size(); i++) {
            BenchmarkResult r = results.get(i);
            RunSummary s = r.summary();
            sb.append(String.format(Locale.US,
                    "    {\"fleetId\": \"%s\", \"scenarioId\": \"%s\", \"algoKey\": \"%s\", \"avgWait\": %.2f, \"avgTravel\": %.2f, \"avgTotal\": %.2f, \"p95Total\": %.2f, \"maxTotal\": %.2f, \"stops\": %d, \"retries\": %d}%s\n",
                    esc(r.fleetId()), esc(r.scenarioId()), esc(r.algoKey()),
                    s.avgWaitS(), s.avgTravelS(), s.avgTotalS(), s.p95TotalS(), s.maxTotalS(),
                    s.totalStops(), s.fullCarRetries(),
                    (i < results.size() - 1 ? "," : "")));
        }
        sb.append("  ]\n");
        sb.append("}\n");
        return sb.toString();
    }

    private static String toMarkdown(int seed, List<BenchmarkResult> results, RunSummary adoOn, RunSummary adoOff) {
        StringBuilder sb = new StringBuilder();
        sb.append("# Modern Elevator Benchmark & Heterogeneous Fleet Study\n\n");
        sb.append("- **Standards:** ISO 8100-32:2020, CIBSE Guide D:2020, EN 81-20 (7-segment S-curve jerk `1.0 m/s³`, motor start delay `0.5 s`, safe unlocking-zone door pre-opening `-0.5 s`, infrared light-curtain dwell `1.0 s`, 15% faster alighting)\n");
        sb.append("- **Seed:** `").append(seed).append("`\n\n");

        sb.append("## 1. EN 81-20 Door Pre-Opening (ADO) Impact\n\n");
        sb.append("| Mode | Avg Wait | Avg Travel | Avg Total | P95 Total | Stops |\n");
        sb.append("|---|---:|---:|---:|---:|---:|\n");
        sb.append(String.format(Locale.US, "| **ADO Enabled (-0.5 s)** | %.2fs | %.2fs | **%.2fs** | %.2fs | %d |\n",
                adoOn.avgWaitS(), adoOn.avgTravelS(), adoOn.avgTotalS(), adoOn.p95TotalS(), adoOn.totalStops()));
        sb.append(String.format(Locale.US, "| **ADO Disabled (0.0 s)** | %.2fs | %.2fs | %.2fs | %.2fs | %d |\n\n",
                adoOff.avgWaitS(), adoOff.avgTravelS(), adoOff.avgTotalS(), adoOff.p95TotalS(), adoOff.totalStops()));

        sb.append("## 2. Algorithm Performance by Fleet & Traffic Scenario (Avg Total Time / P95)\n\n");
        for (FleetSpec f : FLEETS) {
            sb.append("### ").append(f.label()).append("\n\n");
            sb.append("| Traffic Scenario | Rolling-Horizon MPC | Predictive / Stochastic | Exact Branch-and-Bound | Deep RL (Q-Network) | Hybrid Adaptive |\n");
            sb.append("|---|---:|---:|---:|---:|---:|\n");
            for (TrafficScenario sc : TrafficScenario.values()) {
                sb.append("| **").append(sc.title).append("** ");
                for (AlgoEntry a : ALGORITHMS) {
                    BenchmarkResult match = results.stream()
                            .filter(r -> r.fleetId().equals(f.id()) && r.scenarioId().equals(sc.id) && r.algoKey().equals(a.key()))
                            .findFirst().orElseThrow();
                    sb.append(String.format(Locale.US, "| %.2fs *(P95 %.1fs)* ",
                            match.summary().avgTotalS(), match.summary().p95TotalS()));
                }
                sb.append("|\n");
            }
            sb.append("\n");
        }
        return sb.toString();
    }

    private static String esc(String s) {
        return s.replace("\\", "\\\\").replace("\"", "\\\"");
    }
}

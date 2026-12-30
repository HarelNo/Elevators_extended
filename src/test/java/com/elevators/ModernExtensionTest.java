package com.elevators;

import com.elevators.algorithms.BranchAndBoundAlgorithm;
import com.elevators.algorithms.ElevatorAllocator;
import com.elevators.algorithms.HybridAdaptiveAlgorithm;
import com.elevators.algorithms.HybridAdaptiveAlgorithm.TrafficRegime;
import com.elevators.algorithms.PredictiveStochasticAlgorithm;
import com.elevators.algorithms.ReinforcementLearningAlgorithm;
import com.elevators.algorithms.RollingHorizonMpcAlgorithm;
import com.elevators.model.ContractModels.Request;
import com.elevators.model.ContractModels.Response;
import com.elevators.model.ContractModels.SimulationConfig;
import com.elevators.model.ContractValidator;
import com.elevators.model.Kinematics;
import com.elevators.model.ModernPhysics;
import com.elevators.sim.BuildingSimulator.ContractJsonParser;
import com.elevators.sim.BuildingSimulator.RunSummary;
import com.elevators.sim.BuildingSimulator.SimulationEngine;
import com.elevators.sim.TrafficDatasetGenerator;
import com.elevators.sim.TrafficDatasetGenerator.TrafficScenario;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

/**
 * Automated tests for the ISO 8100-32 modern physics, traffic dataset generator,
 * HybridAdaptiveAlgorithm, and modern fleet configurations.
 */
public class ModernExtensionTest {

    public static TestSupport runAll() {
        TestSupport t = new TestSupport("ModernExtensionTest");

        t.test("All 3 modern fleet configs pass strict CONTRACT.md validation", () -> {
            String[] files = {
                    "config/modern_office_3standard.config.json",
                    "config/modern_office_heterogeneous.config.json",
                    "config/modern_office_express.config.json"
            };
            for (String f : files) {
                String json = readUtf8(f);
                SimulationConfig cfg = ContractJsonParser.parseSimulationConfig(json);
                ContractValidator.validateConfig(cfg);
                TestSupport.assertTrue(cfg.building().elevators().size() == 3, f + " should have 3 elevators");
            }
        });

        t.test("ISO 8100-32 S-curve kinematics matches exact analytical formula", () -> {
            double v = 1.0, a = 0.3, j = 0.3;
            // Long trip (d=10 floors): reaches both a and v -> T = d/v + v/a + a/j
            double expectedLong = (10.0 / v) + (v / a) + (a / j);
            double actualLong = Kinematics.travelTimeScurve(10.0, v, a, j);
            TestSupport.assertClose(expectedLong, actualLong, 1e-6, "Full 7-segment S-curve time");

            // Pure jerk-limited short trip: d=0.5 <= 2*a^3/j^2 = 0.6 -> T = cbrt(32*d/j)
            double expectedShort = Math.cbrt((32.0 * 0.5) / j);
            double actualShort = Kinematics.travelTimeScurve(0.5, v, a, j);
            TestSupport.assertClose(expectedShort, actualShort, 1e-6, "Pure jerk-limited short trip");

            // Infinite jerk collapses to exact trapezoidal formula
            double trap = Kinematics.travelTime(10.0, v, a);
            double scurveInf = Kinematics.travelTimeScurve(10.0, v, a, Double.POSITIVE_INFINITY);
            TestSupport.assertClose(trap, scurveInf, 1e-9, "S-curve with infinite jerk == trapezoidal");
        });

        t.test("EN 81-20 door pre-opening applies only on flight arrival, never while parked", () -> {
            ModernPhysics mp = ModernPhysics.MODERN_OFFICE;
            TestSupport.assertClose(1.3, mp.effectiveDoorOpenS(1.8, true), 1e-6, "Pre-opening reduces 1.8s to 1.3s on arrival");
            TestSupport.assertClose(1.8, mp.effectiveDoorOpenS(1.8, false), 1e-6, "No pre-opening when already parked");
        });

        t.test("TrafficDatasetGenerator produces valid deterministic datasets for all 6 ISO/CIBSE scenarios", () -> {
            String json = readUtf8("config/modern_office_3standard.config.json");
            SimulationConfig cfg = ContractJsonParser.parseSimulationConfig(json);
            for (TrafficScenario sc : TrafficScenario.values()) {
                List<Request> run1 = TrafficDatasetGenerator.generate(cfg, sc, 60, 300.0);
                List<Request> run2 = TrafficDatasetGenerator.generate(cfg, sc, 60, 300.0);
                TestSupport.assertEquals(60, run1.size(), sc.id + " request count");
                TestSupport.assertEquals(run1, run2, sc.id + " determinism");
                for (Request r : run1) {
                    ContractValidator.validateRequest(r, cfg);
                }
            }
        });

        t.test("HybridAdaptiveAlgorithm detects traffic regimes and completes heterogeneous fleet simulation", () -> {
            String json = readUtf8("config/modern_office_heterogeneous.config.json");
            SimulationConfig cfg = ContractJsonParser.parseSimulationConfig(json);

            HybridAdaptiveAlgorithm algo = new HybridAdaptiveAlgorithm(ModernPhysics.MODERN_OFFICE);
            algo.initialize(cfg);
            for (int i = 1; i <= 10; i++) {
                Response resp = algo.allocate(new Request("U" + i, i * 2.0, 0, 5 + (i % 10)));
                ContractValidator.validateResponse(resp, new Request("U" + i, i * 2.0, 0, 5 + (i % 10)), cfg);
            }
            TestSupport.assertEquals(TrafficRegime.UP_PEAK, algo.detectRegime(), "Should detect UP_PEAK");

            // Full end-to-end simulation on heterogeneous fleet with modern physics
            List<Request> reqs = TrafficDatasetGenerator.generate(cfg, TrafficScenario.ISO_UP_PEAK, 80, 300.0);
            SimulationEngine engine = new SimulationEngine(cfg, reqs, new HybridAdaptiveAlgorithm(ModernPhysics.MODERN_OFFICE), ModernPhysics.MODERN_OFFICE);
            engine.runToCompletion();
            RunSummary summary = engine.computeSummary();
            TestSupport.assertEquals(80, summary.completedRequests(), "All 80 passengers completed");
            TestSupport.assertTrue(summary.avgTotalS() > 0 && summary.avgWaitS() >= 0, "Valid positive metrics");
        });

        t.test("All 4 new modern strategies (MPC, Predictive, B&B, Deep RL) complete simulation cleanly", () -> {
            String json = readUtf8("config/modern_office_3standard.config.json");
            SimulationConfig cfg = ContractJsonParser.parseSimulationConfig(json);
            List<Request> reqs = TrafficDatasetGenerator.generate(cfg, TrafficScenario.ISO_LUNCH_PEAK, 60, 240.0);
            List<ElevatorAllocator> modernAlgos = List.of(
                    new RollingHorizonMpcAlgorithm(ModernPhysics.MODERN_OFFICE),
                    new PredictiveStochasticAlgorithm(ModernPhysics.MODERN_OFFICE),
                    new BranchAndBoundAlgorithm(ModernPhysics.MODERN_OFFICE),
                    new ReinforcementLearningAlgorithm(ModernPhysics.MODERN_OFFICE)
            );
            for (ElevatorAllocator algo : modernAlgos) {
                SimulationEngine engine = new SimulationEngine(cfg, reqs, algo, ModernPhysics.MODERN_OFFICE);
                engine.runToCompletion();
                RunSummary s = engine.computeSummary();
                TestSupport.assertEquals(60, s.completedRequests(), algo.getName() + " completed all 60 requests");
                TestSupport.assertTrue(s.avgTotalS() > 0 && s.avgWaitS() >= 0, algo.getName() + " valid positive metrics");
            }
        });

        t.summary();
        return t;
    }

    private static String readUtf8(String path) {
        try {
            return Files.readString(Path.of(path), StandardCharsets.UTF_8);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }
}

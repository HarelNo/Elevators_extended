package com.elevators.sim;

import com.elevators.model.ContractModels.Building;
import com.elevators.model.ContractModels.Elevator;
import com.elevators.model.ContractModels.Request;
import com.elevators.model.ContractModels.SimulationConfig;
import com.elevators.model.ModernPhysics;
import com.elevators.sim.BenchmarkSuiteRunner.AlgoEntry;
import com.elevators.sim.BenchmarkSuiteRunner.FleetSpec;
import com.elevators.sim.BuildingSimulator.CarRuntime;
import com.elevators.sim.BuildingSimulator.ContractJsonParser;
import com.elevators.sim.BuildingSimulator.RunSummary;
import com.elevators.sim.BuildingSimulator.SimulationEngine;
import com.elevators.sim.TrafficDatasetGenerator.TrafficScenario;
import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;

import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.URI;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.Executors;

/**
 * Lightweight zero-dependency local HTTP server (JDK HttpServer) powering the Modern Web Dashboard.
 *
 * Endpoints:
 *   GET  /                     -> web/index.html
 *   GET  /api/benchmark        -> web/benchmark_data.json
 *   GET  /api/simulate?...     -> runs real Java SimulationEngine and returns JSON timeline frames + KPIs
 */
public final class WebDashboardServer {

    public static final int DEFAULT_PORT = 8080;

    public static void main(String[] args) throws Exception {
        int port = DEFAULT_PORT;
        for (int i = 0; i < args.length; i++) {
            if ("--port".equals(args[i]) && i + 1 < args.length) {
                port = Integer.parseInt(args[++i]);
            }
        }

        // Ensure benchmark_data.json exists
        Path benchPath = Path.of("web/benchmark_data.json");
        if (!Files.exists(benchPath)) {
            System.out.println("Generating benchmark_data.json on startup...");
            BenchmarkSuiteRunner.main(new String[0]);
        }

        HttpServer server = HttpServer.create(new InetSocketAddress("127.0.0.1", port), 0);
        server.createContext("/api/benchmark", WebDashboardServer::handleBenchmark);
        server.createContext("/api/simulate", WebDashboardServer::handleSimulate);
        server.createContext("/", WebDashboardServer::handleStatic);
        server.setExecutor(Executors.newFixedThreadPool(4));
        server.start();

        System.out.println("==================================================================");
        System.out.println("  Smart Elevator Modern Web Dashboard running at:");
        System.out.println("  -> http://localhost:" + port);
        System.out.println("  Press Ctrl+C to stop.");
        System.out.println("==================================================================");
    }

    private static void handleStatic(HttpExchange ex) throws IOException {
        String path = ex.getRequestURI().getPath();
        if (path == null || path.equals("/") || path.isEmpty()) {
            path = "/index.html";
        }
        // Prevent path traversal
        if (path.contains("..")) {
            sendText(ex, 403, "text/plain", "Forbidden");
            return;
        }
        Path file = Path.of("web", path.substring(1));
        if (!Files.exists(file) || Files.isDirectory(file)) {
            sendText(ex, 404, "text/plain", "Not Found: " + path);
            return;
        }
        String contentType = guessContentType(path);
        byte[] bytes = Files.readAllBytes(file);
        ex.getResponseHeaders().set("Content-Type", contentType);
        ex.getResponseHeaders().set("Cache-Control", "no-cache");
        ex.sendResponseHeaders(200, bytes.length);
        try (OutputStream os = ex.getResponseBody()) {
            os.write(bytes);
        }
    }

    private static void handleBenchmark(HttpExchange ex) throws IOException {
        Path file = Path.of("web/benchmark_data.json");
        if (!Files.exists(file)) {
            sendText(ex, 404, "application/json", "{\"error\":\"benchmark_data.json not found\"}");
            return;
        }
        byte[] bytes = Files.readAllBytes(file);
        ex.getResponseHeaders().set("Content-Type", "application/json; charset=utf-8");
        ex.getResponseHeaders().set("Cache-Control", "no-cache");
        ex.sendResponseHeaders(200, bytes.length);
        try (OutputStream os = ex.getResponseBody()) {
            os.write(bytes);
        }
    }

    private static void handleSimulate(HttpExchange ex) throws IOException {
        try {
            Map<String, String> q = parseQuery(ex.getRequestURI());
            String fleetId = q.getOrDefault("fleet", "3std");
            String scenarioId = q.getOrDefault("scenario", "iso_up_peak");
            String algoKey = q.getOrDefault("algo", "hybrid");
            int seed = Integer.parseInt(q.getOrDefault("seed", "42"));
            boolean modern = Boolean.parseBoolean(q.getOrDefault("modern", "true"));
            boolean preopen = Boolean.parseBoolean(q.getOrDefault("preopen", "true"));

            FleetSpec fleet = BenchmarkSuiteRunner.FLEETS.stream()
                    .filter(f -> f.id().equalsIgnoreCase(fleetId))
                    .findFirst()
                    .orElse(BenchmarkSuiteRunner.FLEETS.get(0));
            TrafficScenario scenario = TrafficScenario.fromId(scenarioId);
            AlgoEntry algo = BenchmarkSuiteRunner.ALGORITHMS.stream()
                    .filter(a -> a.key().equalsIgnoreCase(algoKey))
                    .findFirst()
                    .orElse(BenchmarkSuiteRunner.ALGORITHMS.get(4));

            ModernPhysics physics = !modern
                    ? ModernPhysics.LEGACY_CONTRACT
                    : (preopen ? ModernPhysics.MODERN_OFFICE : ModernPhysics.MODERN_OFFICE_NO_PREOPEN);

            String rawJson = Files.readString(Path.of(fleet.configPath()), StandardCharsets.UTF_8);
            SimulationConfig cfg = ContractJsonParser.parseSimulationConfig(rawJson);
            cfg = new SimulationConfig(seed, cfg.building());

            // Generate requests from base 3-standard building so every fleet receives identical traffic
            String baseJson = Files.readString(Path.of(BenchmarkSuiteRunner.FLEETS.get(0).configPath()), StandardCharsets.UTF_8);
            SimulationConfig baseCfg = new SimulationConfig(seed, ContractJsonParser.parseSimulationConfig(baseJson).building());
            List<Request> requests = TrafficDatasetGenerator.generate(baseCfg, scenario);

            SimulationEngine engine = new SimulationEngine(cfg, requests, algo.create(physics), physics);

            // Sample animation timeline every 1.0s (up to 1800 frames max)
            StringBuilder framesJson = new StringBuilder();
            framesJson.append("[");
            double dt = (scenario.durationS > 800) ? 1.5 : 0.75;
            double t = 0.0;
            int frameCount = 0;
            while (!engine.isFinished() && frameCount < 1600) {
                engine.advanceTo(t);
                if (frameCount > 0) framesJson.append(",");
                appendFrameJson(framesJson, t, engine);
                t += dt;
                frameCount++;
            }
            // Final frame at completion
            engine.runToCompletion();
            if (frameCount > 0) framesJson.append(",");
            appendFrameJson(framesJson, engine.getCurrentTime(), engine);
            framesJson.append("]");

            RunSummary summary = engine.computeSummary();
            String responseJson = buildSimulateResponse(fleet, scenario, algo, cfg.building(), physics, summary, framesJson.toString());
            sendText(ex, 200, "application/json; charset=utf-8", responseJson);
        } catch (Exception e) {
            sendText(ex, 500, "application/json; charset=utf-8",
                    "{\"error\":\"" + esc(e.getMessage() != null ? e.getMessage() : e.toString()) + "\"}");
        }
    }

    private static void appendFrameJson(StringBuilder sb, double t, SimulationEngine engine) {
        sb.append(String.format(Locale.US, "{\"t\":%.2f,\"completed\":%d,\"inTransit\":%d,\"assigned\":%d,\"cars\":[",
                t, engine.getCompletedCount(), engine.getInTransitCount(), engine.getAssignedCount()));
        int ci = 0;
        for (CarRuntime car : engine.getCars().values()) {
            if (ci++ > 0) sb.append(",");
            sb.append(String.format(Locale.US,
                    "{\"id\":\"%s\",\"floor\":%.3f,\"status\":\"%s\",\"dir\":%d,\"onboard\":%d,\"cap\":%d,\"stops\":%d}",
                    esc(car.spec.id()), car.currentFractionalFloor(t), car.status.name(),
                    car.direction, car.onboard.size(), car.spec.maxPersons(), car.totalStops));
        }
        sb.append("],\"waiting\":{");
        int wi = 0;
        for (Map.Entry<Integer, Integer> entry : engine.getWaitingCountsByFloor().entrySet()) {
            if (entry.getValue() <= 0) continue;
            if (wi++ > 0) sb.append(",");
            sb.append("\"").append(entry.getKey()).append("\":").append(entry.getValue());
        }
        sb.append("}}");
    }

    private static String buildSimulateResponse(FleetSpec fleet, TrafficScenario scenario, AlgoEntry algo,
                                                Building building, ModernPhysics physics,
                                                RunSummary summary, String framesJson) {
        int minFloor = building.floors().minFloor();
        int maxFloor = building.floors().maxFloor();
        int lobby = (building.metadata() != null && building.metadata().lobbyFloor() != null)
                ? building.metadata().lobbyFloor() : minFloor;

        StringBuilder sb = new StringBuilder();
        sb.append("{");
        sb.append(String.format(Locale.US, "\"fleet\":{\"id\":\"%s\",\"label\":\"%s\"},", esc(fleet.id()), esc(fleet.label())));
        sb.append(String.format(Locale.US, "\"scenario\":{\"id\":\"%s\",\"title\":\"%s\"},", esc(scenario.id), esc(scenario.title)));
        sb.append(String.format(Locale.US, "\"algo\":{\"key\":\"%s\",\"label\":\"%s\"},", esc(algo.key()), esc(algo.label())));
        sb.append(String.format(Locale.US, "\"physics\":{\"modern\":%b,\"preopen\":%b},", physics.enabled(), physics.doorPreOpeningEnabled()));
        sb.append(String.format(Locale.US, "\"building\":{\"name\":\"%s\",\"minFloor\":%d,\"maxFloor\":%d,\"lobby\":%d,\"elevators\":[",
                esc(building.name()), minFloor, maxFloor, lobby));
        List<Elevator> elevs = building.elevators();
        for (int i = 0; i < elevs.size(); i++) {
            Elevator e = elevs.get(i);
            if (i > 0) sb.append(",");
            sb.append(String.format(Locale.US,
                    "{\"id\":\"%s\",\"maxPersons\":%d,\"maxSpeed\":%.2f,\"doorOpenS\":%.2f,\"doorCloseS\":%.2f,\"servedFloors\":%s}",
                    esc(e.id()), e.maxPersons(), e.maxSpeedFloorsPerS(), e.doorOpenS(), e.doorCloseS(),
                    e.floors().toSortedSet().toString()));
        }
        sb.append("]},");
        sb.append(String.format(Locale.US,
                "\"summary\":{\"totalRequests\":%d,\"completed\":%d,\"avgWait\":%.2f,\"avgTravel\":%.2f,\"avgTotal\":%.2f,\"p95Total\":%.2f,\"maxTotal\":%.2f,\"stops\":%d,\"retries\":%d},",
                summary.totalRequests(), summary.completedRequests(), summary.avgWaitS(), summary.avgTravelS(),
                summary.avgTotalS(), summary.p95TotalS(), summary.maxTotalS(), summary.totalStops(), summary.fullCarRetries()));
        sb.append("\"frames\":").append(framesJson);
        sb.append("}");
        return sb.toString();
    }

    private static Map<String, String> parseQuery(URI uri) {
        Map<String, String> map = new HashMap<>();
        String raw = uri.getRawQuery();
        if (raw == null || raw.isEmpty()) return map;
        for (String pair : raw.split("&")) {
            int idx = pair.indexOf('=');
            if (idx > 0) {
                map.put(pair.substring(0, idx), pair.substring(idx + 1));
            }
        }
        return map;
    }

    private static String guessContentType(String path) {
        if (path.endsWith(".html")) return "text/html; charset=utf-8";
        if (path.endsWith(".css")) return "text/css; charset=utf-8";
        if (path.endsWith(".js")) return "application/javascript; charset=utf-8";
        if (path.endsWith(".json")) return "application/json; charset=utf-8";
        if (path.endsWith(".svg")) return "image/svg+xml";
        return "application/octet-stream";
    }

    private static void sendText(HttpExchange ex, int status, String contentType, String body) throws IOException {
        byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
        ex.getResponseHeaders().set("Content-Type", contentType);
        ex.sendResponseHeaders(status, bytes.length);
        try (OutputStream os = ex.getResponseBody()) {
            os.write(bytes);
        }
    }

    private static String esc(String s) {
        return s.replace("\\", "\\\\").replace("\"", "\\\"").replace("\n", " ");
    }
}

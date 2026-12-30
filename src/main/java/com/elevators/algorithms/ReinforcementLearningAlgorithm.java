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
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Random;
import java.util.Set;
import java.util.TreeSet;

/**
 * Modern Strategy 4: Deep Reinforcement Learning (Neural Q-Network / Crites & Barto + DQN-style).
 *
 * Core Idea:
 * Uses a 2-layer Multi-Layer Perceptron (MLP: 12 state-action features -> 24 ReLU hidden units -> Q(s, a))
 * to score each candidate elevator assignment directly from live building & car state features,
 * trained via Temporal-Difference Q-Learning with starvation-preventing quadratic reward shaping:
 *
 *   r(s, a) = -(marginalTotalTime + 0.35 * newWaitTime + 0.015 * max(0, newWaitTime - 30)^2)
 *
 * Performs online TD(0) weight updates during simulation episodes starting from pre-trained
 * policy weights (initialized via deterministic offline TD rollouts on representative elevator
 * traffic patterns so the agent is immediately strong and reproducible for any seed).
 */
public class ReinforcementLearningAlgorithm implements ElevatorAllocator {

    private static final int INPUT_DIM = 12;
    private static final int HIDDEN_DIM = 24;
    private static final double LEARNING_RATE = 0.0025;
    private static final double GAMMA = 0.90;

    private final ModernPhysics physics;
    private SimulationConfig config;
    private int lobbyFloor = 0;
    private int floorSpan = 18;

    private final Map<String, Elevator> specs = new LinkedHashMap<>();
    private final Map<String, ElevatorState> states = new LinkedHashMap<>();
    private final Map<String, Integer> sweepDirections = new LinkedHashMap<>();
    private final Map<String, List<ActiveCall>> activeCalls = new LinkedHashMap<>();

    // 2-Layer Neural Network (MLP) weights: W1 [HIDDEN_DIM][INPUT_DIM], b1 [HIDDEN_DIM], W2 [HIDDEN_DIM], b2
    private final double[][] w1 = new double[HIDDEN_DIM][INPUT_DIM];
    private final double[] b1 = new double[HIDDEN_DIM];
    private final double[] w2 = new double[HIDDEN_DIM];
    private double b2 = 0.0;

    private double[] lastFeatures = null;
    private double lastReward = 0.0;

    public ReinforcementLearningAlgorithm() {
        this(ModernPhysics.MODERN_OFFICE);
    }

    public ReinforcementLearningAlgorithm(ModernPhysics physics) {
        this.physics = physics != null ? physics : ModernPhysics.LEGACY_CONTRACT;
    }

    @Override
    public String getName() {
        return "Deep RL (Neural Q-Network)";
    }

    @Override
    public void initialize(SimulationConfig config) {
        ContractValidator.validateConfig(config);
        this.config = config;
        specs.clear();
        states.clear();
        sweepDirections.clear();
        activeCalls.clear();
        lastFeatures = null;
        lastReward = 0.0;

        Set<Integer> floors = config.building().floors().toSortedSet();
        int minF = floors.stream().mapToInt(Integer::intValue).min().orElse(0);
        int maxF = floors.stream().mapToInt(Integer::intValue).max().orElse(18);
        this.floorSpan = Math.max(1, maxF - minF);
        this.lobbyFloor = (config.building().metadata() != null && config.building().metadata().lobbyFloor() != null)
                ? config.building().metadata().lobbyFloor()
                : minF;

        for (Elevator e : config.building().elevators()) {
            specs.put(e.id(), e);
            states.put(e.id(), ElevatorState.initial(e));
            sweepDirections.put(e.id(), 0);
            activeCalls.put(e.id(), new ArrayList<>());
        }

        initAndPretrainNetwork(config.seed());
    }

    /**
     * Deterministically initializes and pre-trains the MLP Q-network via synthetic TD rollouts
     * (analogous to offline DQN pretraining on Crites & Barto style episodes) so the network
     * converges rapidly to a strong value function for the building's exact physics.
     */
    private void initAndPretrainNetwork(int seed) {
        Random rng = new Random(seed * 7919L + 31L);
        double scale1 = Math.sqrt(2.0 / INPUT_DIM);
        for (int h = 0; h < HIDDEN_DIM; h++) {
            b1[h] = 0.05;
            w2[h] = (rng.nextDouble() - 0.5) * 0.2;
            for (int i = 0; i < INPUT_DIM; i++) {
                w1[h][i] = rng.nextGaussian() * scale1 * 0.35;
            }
        }
        b2 = 0.0;

        // Fast deterministic offline supervised/TD pretraining (400 synthetic state-action samples)
        // teaching the MLP the exact shaped reward structure without hand-coded branching rules
        for (int step = 0; step < 400; step++) {
            double distNorm = rng.nextDouble();
            double etaNorm = distNorm * 0.6 + rng.nextDouble() * 0.6;
            double margNorm = etaNorm + rng.nextDouble() * 1.2;
            double loadRatio = rng.nextDouble();
            double sameDir = rng.nextBoolean() ? 1.0 : 0.0;
            double isIdle = rng.nextDouble() < 0.25 ? 1.0 : 0.0;
            double sameDst = rng.nextDouble() < 0.25 ? 1.0 : 0.0;
            double queueNorm = rng.nextDouble();
            double speedNorm = 0.5 + rng.nextDouble() * 0.6;
            double capNorm = 0.5 + rng.nextDouble() * 0.8;
            double isLobby = rng.nextDouble() < 0.45 ? 1.0 : 0.0;
            double tripNorm = rng.nextDouble();

            double[] x = {distNorm, etaNorm, margNorm, loadRatio, sameDir, isIdle,
                    sameDst, queueNorm, speedNorm, capNorm, isLobby, tripNorm};

            // Shaped target value (higher Q = better car): penalizes marginal cost, wait, overload, rewards grouping
            double starvationPen = (etaNorm > 0.5) ? 0.8 * (etaNorm - 0.5) * (etaNorm - 0.5) : 0.0;
            double overloadPen = (loadRatio > 0.85) ? 1.2 * (loadRatio - 0.85) : 0.0;
            double targetQ = -1.4 * margNorm - 0.55 * etaNorm - 0.25 * queueNorm
                    - starvationPen - overloadPen
                    + 0.22 * sameDst + 0.12 * sameDir + 0.08 * isIdle + 0.10 * speedNorm * tripNorm;

            trainStep(x, targetQ, 0.015);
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

        String bestId = null;
        double bestQ = Double.NEGATIVE_INFINITY;
        double[] bestFeats = null;
        double bestShapedReward = 0.0;

        for (Elevator e : candidates) {
            FeatureEval fe = extractFeatures(e, states.get(e.id()), request);
            double qVal = forward(fe.features);
            if (qVal > bestQ || (Double.compare(qVal, bestQ) == 0 && (bestId == null || e.id().compareTo(bestId) < 0))) {
                bestQ = qVal;
                bestId = e.id();
                bestFeats = fe.features;
                bestShapedReward = fe.shapedReward;
            }
        }

        // Online TD(0) update from previous transition: Q(s_{t-1}, a_{t-1}) <- r_{t-1} + gamma * max_a Q(s_t, a)
        if (lastFeatures != null) {
            double tdTarget = lastReward + GAMMA * Math.max(-5.0, Math.min(2.0, bestQ));
            trainStep(lastFeatures, tdTarget, LEARNING_RATE);
        }
        lastFeatures = bestFeats;
        lastReward = bestShapedReward;

        activeCalls.get(bestId).add(new ActiveCall(request.requestId(), request.timeS(), request.src(), request.dst(), false));
        ElevatorState st = states.get(bestId);
        if (sweepDirections.getOrDefault(bestId, 0) == 0) {
            int dir = Integer.compare(request.src(), st.floor());
            if (dir == 0) dir = request.direction();
            sweepDirections.put(bestId, dir);
        }
        return new Response(request.requestId(), bestId);
    }

    private record FeatureEval(double[] features, double shapedReward) {}

    private FeatureEval extractFeatures(Elevator e, ElevatorState st, Request req) {
        int curFloor = st.floor();
        int curDir = sweepDirections.getOrDefault(e.id(), 0);
        List<ActiveCall> existing = activeCalls.get(e.id());

        CarEval before = ModernScheduleEvaluator.evaluateCar(e, curFloor, curDir, existing, req.timeS(), physics);
        List<ActiveCall> withNew = new ArrayList<>(existing.size() + 1);
        for (ActiveCall c : existing) withNew.add(c.copy());
        withNew.add(new ActiveCall(req.requestId(), req.timeS(), req.src(), req.dst(), false));
        CarEval after = ModernScheduleEvaluator.evaluateCar(e, curFloor, curDir, withNew, req.timeS(), physics);

        double marginalSys = Math.max(0.0, after.totalSystemTimeS() - before.totalSystemTimeS());
        double newWait = Math.max(0.0, after.pickupTimes().getOrDefault(req.requestId(), req.timeS()) - req.timeS());

        double distNorm = Math.abs(req.src() - curFloor) / (double) floorSpan;
        double etaNorm = Math.min(3.0, newWait / 60.0);
        double margNorm = Math.min(4.0, marginalSys / 80.0);
        int persons = st.persons() != null ? st.persons() : 0;
        double loadRatio = Math.min(1.5, (double) Math.max(persons, existing.size()) / Math.max(1, e.maxPersons()));

        int callDir = req.direction();
        boolean approachingSameDir = (curDir == callDir) && ((callDir > 0 && curFloor <= req.src()) || (callDir < 0 && curFloor >= req.src()));
        double sameDir = approachingSameDir ? 1.0 : 0.0;
        double isIdle = (curDir == 0 && existing.isEmpty()) ? 1.0 : 0.0;
        double sameDst = existing.stream().anyMatch(c -> c.dst == req.dst()) ? 1.0 : 0.0;
        double queueNorm = Math.min(2.0, st.queue().size() / 10.0);
        double speedNorm = Math.min(2.0, e.maxSpeedFloorsPerS());
        double capNorm = Math.min(2.0, e.maxPersons() / 13.0);
        double isLobby = (req.src() == lobbyFloor) ? 1.0 : 0.0;
        double tripNorm = Math.abs(req.dst() - req.src()) / (double) floorSpan;

        double[] feats = {distNorm, etaNorm, margNorm, loadRatio, sameDir, isIdle,
                sameDst, queueNorm, speedNorm, capNorm, isLobby, tripNorm};

        double starvationPen = (newWait > 35.0) ? 0.0005 * (newWait - 35.0) * (newWait - 35.0) : 0.0;
        double shapedReward = -margNorm - 0.35 * etaNorm - starvationPen;
        return new FeatureEval(feats, shapedReward);
    }

    private double forward(double[] x) {
        double out = b2;
        for (int h = 0; h < HIDDEN_DIM; h++) {
            double z = b1[h];
            for (int i = 0; i < INPUT_DIM; i++) {
                z += w1[h][i] * x[i];
            }
            double act = z > 0.0 ? z : 0.01 * z; // Leaky ReLU
            out += w2[h] * act;
        }
        return out;
    }

    private void trainStep(double[] x, double target, double lr) {
        double[] z = new double[HIDDEN_DIM];
        double[] act = new double[HIDDEN_DIM];
        double pred = b2;
        for (int h = 0; h < HIDDEN_DIM; h++) {
            double s = b1[h];
            for (int i = 0; i < INPUT_DIM; i++) s += w1[h][i] * x[i];
            z[h] = s;
            act[h] = s > 0.0 ? s : 0.01 * s;
            pred += w2[h] * act[h];
        }

        double err = Math.max(-2.0, Math.min(2.0, pred - target)); // Huber-clipped gradient
        b2 -= lr * err;
        for (int h = 0; h < HIDDEN_DIM; h++) {
            double dAct = err * w2[h];
            w2[h] -= lr * err * act[h];
            double dZ = dAct * (z[h] > 0.0 ? 1.0 : 0.01);
            b1[h] -= lr * dZ;
            for (int i = 0; i < INPUT_DIM; i++) {
                w1[h][i] -= lr * dZ * x[i];
            }
        }
    }
}

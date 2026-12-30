package com.elevators.model;

/**
 * Modern elevator physical timing parameters based on published industry standards:
 * - ISO 8100-32:2020 (Planning and selection of passenger lifts)
 * - CIBSE Guide D:2020 (Transportation systems in buildings)
 * - EN 81-20 (Safety rules for lifts — unlocking zone & door kinetic energy limits)
 *
 * When {@link #LEGACY_CONTRACT} is used, the simulator behaves identically to CONTRACT.md
 * (trapezoidal/triangular kinematics, no start delay, no door pre-opening, no extra dwell),
 * preserving 100% compatibility with existing CONTRACT.md unit tests.
 */
public record ModernPhysics(
        boolean enabled,
        double floorHeightMeters,
        double jerkMetersPerS3,
        double startDelayS,
        boolean doorPreOpeningEnabled,
        double doorPreOpeningGainS,
        double doorDwellS,
        double alightTimeFactor
) {
    /**
     * Exact CONTRACT.md baseline mode (no jerk, no start delay, no pre-opening, no dwell).
     */
    public static final ModernPhysics LEGACY_CONTRACT = new ModernPhysics(
            false, 3.5, Double.POSITIVE_INFINITY, 0.0, false, 0.0, 0.0, 1.0);

    /**
     * Modern high-performance office elevator standard (ISO 8100-32 / CIBSE Guide D / EN 81-20).
     * - 3.5 m floor-to-floor height
     * - 1.0 m/s^3 S-curve jerk limit
     * - 0.5 s ISO 8100-32 motor start delay (t_sd)
     * - EN 81-20 compliant Advanced Door Opening (ADO) within unlocking zone (-0.5 s effective door open)
     * - 1.0 s infrared light-curtain dwell after last passenger transfer
     * - Alighting passengers exit 15% faster than boarding passengers
     */
    public static final ModernPhysics MODERN_OFFICE = new ModernPhysics(
            true, 3.5, 1.0, 0.5, true, 0.5, 1.0, 0.85);

    /**
     * Modern residential elevator standard (3.0 m floor height, slightly gentler 0.8 m/s^3 jerk).
     */
    public static final ModernPhysics MODERN_RESIDENTIAL = new ModernPhysics(
            true, 3.0, 0.8, 0.5, true, 0.4, 1.2, 0.88);

    /**
     * Modern office without door pre-opening (for A/B comparison of EN 81-20 ADO impact).
     */
    public static final ModernPhysics MODERN_OFFICE_NO_PREOPEN = new ModernPhysics(
            true, 3.5, 1.0, 0.5, false, 0.0, 1.0, 0.85);

    public double jerkFloorsPerS3() {
        if (!enabled || !Double.isFinite(jerkMetersPerS3) || floorHeightMeters <= 0) {
            return Double.POSITIVE_INFINITY;
        }
        return jerkMetersPerS3 / floorHeightMeters;
    }

    /**
     * Effective door opening duration after accounting for safe EN 81-20 unlocking-zone pre-opening
     * (only applies when arriving from a flight, never when opening doors while already parked).
     */
    public double effectiveDoorOpenS(double nominalDoorOpenS, boolean arrivingFromFlight) {
        if (!enabled || !doorPreOpeningEnabled || !arrivingFromFlight) {
            return nominalDoorOpenS;
        }
        return Math.max(0.8, nominalDoorOpenS - doorPreOpeningGainS);
    }

    /**
     * Effective start delay before motion begins after doors are locked.
     */
    public double effectiveStartDelayS() {
        return enabled ? startDelayS : 0.0;
    }

    /**
     * Minimum door dwell (photocell clearance) after last passenger finishes boarding/alighting.
     */
    public double effectiveDoorDwellS(int passengerMovements) {
        if (!enabled) {
            return 0.0;
        }
        return passengerMovements > 0 ? doorDwellS : Math.min(doorDwellS, 0.5);
    }

    /**
     * Returns the appropriate ModernPhysics preset for a given building type.
     */
    public static ModernPhysics forBuildingType(ContractModels.BuildingType type) {
        if (type == ContractModels.BuildingType.RESIDENTIAL) {
            return MODERN_RESIDENTIAL;
        }
        return MODERN_OFFICE;
    }
}

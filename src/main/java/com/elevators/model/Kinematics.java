package com.elevators.model;

import com.elevators.model.ContractModels.Elevator;

/**
 * Physics & kinematics helper implementing:
 * 1) CONTRACT.md §7 / SPEC.md §5: constant acceleration, cruise, symmetric constant deceleration.
 * 2) ISO 8100-32 / CIBSE Guide D: full 7-segment jerk-limited S-curve kinematics + start delay.
 */
public final class Kinematics {

    private Kinematics() {}

    /**
     * Exact travel time (seconds) to move between two floors from standstill to standstill (CONTRACT.md mode).
     */
    public static double travelTime(int fromFloor, int toFloor, Elevator elevator) {
        return travelTime(Math.abs(toFloor - fromFloor),
                elevator.maxSpeedFloorsPerS(),
                elevator.accelerationFloorsPerS2());
    }

    /**
     * Travel time (seconds) using the specified ModernPhysics profile (S-curve + start delay when enabled).
     */
    public static double travelTime(int fromFloor, int toFloor, Elevator elevator, ModernPhysics physics) {
        double dist = Math.abs(toFloor - fromFloor);
        if (dist <= 0.0) {
            return 0.0;
        }
        if (physics == null || !physics.enabled()) {
            return travelTime(dist, elevator.maxSpeedFloorsPerS(), elevator.accelerationFloorsPerS2());
        }
        return physics.effectiveStartDelayS()
                + travelTimeScurve(dist, elevator.maxSpeedFloorsPerS(),
                        elevator.accelerationFloorsPerS2(), physics.jerkFloorsPerS3());
    }

    /**
     * Exact travel time (seconds) for distance d (in floors) given maxSpeed (floors/s)
     * and symmetric acceleration/deceleration (floors/s^2) without jerk limit.
     */
    public static double travelTime(double distanceFloors, double maxSpeed, double acceleration) {
        double d = Math.abs(distanceFloors);
        if (d <= 0.0) {
            return 0.0;
        }
        double dCrit = (maxSpeed * maxSpeed) / acceleration;
        if (d <= dCrit) {
            // Triangular velocity profile: never reaches maxSpeed
            return 2.0 * Math.sqrt(d / acceleration);
        } else {
            // Trapezoidal velocity profile: accelerate, cruise, decelerate
            return (d / maxSpeed) + (maxSpeed / acceleration);
        }
    }

    /**
     * Exact 7-segment jerk-limited S-curve flight time (ISO 8100-32 / CIBSE Guide D).
     */
    public static double travelTimeScurve(double distanceFloors, double v, double a, double j) {
        double d = Math.abs(distanceFloors);
        if (d <= 0.0) {
            return 0.0;
        }
        if (!Double.isFinite(j) || j <= 0.0) {
            return travelTime(d, v, a);
        }

        boolean accelLimited = (a * a) < (v * j);
        if (accelLimited) {
            double dMinAccel = (2.0 * a * a * a) / (j * j);
            double dMinCruise = (v * v) / a + (v * a) / j;
            if (d <= dMinAccel) {
                // Case 1: Pure jerk-limited (reaches neither max a nor max v)
                return Math.cbrt((32.0 * d) / j);
            } else if (d <= dMinCruise) {
                // Case 2: Reaches max a, never reaches max v
                double tj = a / j;
                return tj + Math.sqrt(tj * tj + (4.0 * d) / a);
            } else {
                // Case 4: Full 7-segment S-curve (reaches both max a and max v)
                return (d / v) + (v / a) + (a / j);
            }
        } else {
            double dMinCruise = 2.0 * v * Math.sqrt(v / j);
            if (d <= dMinCruise) {
                // Case 1: Pure jerk-limited
                return Math.cbrt((32.0 * d) / j);
            } else {
                // Case 3: Reaches max v without reaching max a
                return (d / v) + 2.0 * Math.sqrt(v / j);
            }
        }
    }

    /**
     * Continuous fractional floor position at elapsed seconds into a trip from startFloor to endFloor.
     * Used for smooth GUI animation; integer floor reporting uses last-passed floor.
     */
    public static double floorAtTime(double startFloor, double endFloor, double elapsedS,
                                     double maxSpeed, double acceleration) {
        double delta = endFloor - startFloor;
        double d = Math.abs(delta);
        if (d <= 0.0 || elapsedS <= 0.0) {
            return startFloor;
        }
        double totalTime = travelTime(d, maxSpeed, acceleration);
        if (elapsedS >= totalTime) {
            return endFloor;
        }

        double dir = Math.signum(delta);
        double dCrit = (maxSpeed * maxSpeed) / acceleration;
        double covered;

        if (d <= dCrit) {
            double tHalf = totalTime / 2.0;
            if (elapsedS <= tHalf) {
                covered = 0.5 * acceleration * elapsedS * elapsedS;
            } else {
                double rem = totalTime - elapsedS;
                covered = d - 0.5 * acceleration * rem * rem;
            }
        } else {
            double tAccel = maxSpeed / acceleration;
            double dAccel = 0.5 * acceleration * tAccel * tAccel;
            double tCruiseEnd = totalTime - tAccel;
            if (elapsedS <= tAccel) {
                covered = 0.5 * acceleration * elapsedS * elapsedS;
            } else if (elapsedS <= tCruiseEnd) {
                covered = dAccel + maxSpeed * (elapsedS - tAccel);
            } else {
                double rem = totalTime - elapsedS;
                covered = d - 0.5 * acceleration * rem * rem;
            }
        }

        return startFloor + dir * covered;
    }

    /**
     * Smooth fractional floor position with ISO 8100-32 start delay and S-curve easing.
     */
    public static double floorAtTime(double startFloor, double endFloor, double elapsedS,
                                     Elevator elevator, ModernPhysics physics) {
        if (physics == null || !physics.enabled()) {
            return floorAtTime(startFloor, endFloor, elapsedS,
                    elevator.maxSpeedFloorsPerS(), elevator.accelerationFloorsPerS2());
        }
        double startDelay = physics.effectiveStartDelayS();
        if (elapsedS <= startDelay) {
            return startFloor;
        }
        double motionElapsed = elapsedS - startDelay;
        double d = Math.abs(endFloor - startFloor);
        double flightTime = travelTimeScurve(d, elevator.maxSpeedFloorsPerS(),
                elevator.accelerationFloorsPerS2(), physics.jerkFloorsPerS3());
        if (flightTime <= 0.0 || motionElapsed >= flightTime) {
            return endFloor;
        }
        // Smooth C2 quintic-blended S-curve progress matching exact total flight time
        double u = motionElapsed / flightTime;
        double smoothU = u * u * u * (u * (6.0 * u - 15.0) + 10.0);
        return startFloor + (endFloor - startFloor) * smoothU;
    }

    /**
     * Nominal stop duration (seconds) for an elevator when kPassengers board or alight (CONTRACT.md mode).
     */
    public static double nominalStopDuration(Elevator elevator, int boardingAndAlightingCount) {
        return elevator.doorOpenS()
                + elevator.doorCloseS()
                + Math.max(0, boardingAndAlightingCount) * elevator.boardingTimeS().mean();
    }

    /**
     * Modern ISO 8100-32 / CIBSE Guide D nominal stop duration including pre-opening & dwell.
     */
    public static double nominalStopDuration(Elevator elevator, int boardingCount, int alightingCount,
                                             ModernPhysics physics) {
        if (physics == null || !physics.enabled()) {
            return nominalStopDuration(elevator, boardingCount + alightingCount);
        }
        int total = Math.max(0, boardingCount) + Math.max(0, alightingCount);
        double transfer = Math.max(0, boardingCount) * elevator.boardingTimeS().mean()
                + Math.max(0, alightingCount) * elevator.boardingTimeS().mean() * physics.alightTimeFactor();
        return physics.effectiveDoorOpenS(elevator.doorOpenS(), true)
                + transfer
                + physics.effectiveDoorDwellS(total)
                + elevator.doorCloseS();
    }
}

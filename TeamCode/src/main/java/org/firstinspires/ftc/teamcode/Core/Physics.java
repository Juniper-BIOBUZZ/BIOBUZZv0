package org.firstinspires.ftc.teamcode.Core;

import com.acmerobotics.dashboard.config.Config;

@Config
public final class Physics {
    public static final double GRAVITY = 386.09;
    public static double WHEEL_DIAMETER_MM = 96.0;
    public static double BALL_SPEED_FRACTION = 0.70;
    public static double LAUNCH_AT_SERVO_ZERO_DEG = 99.81;
    public static double LAUNCH_AT_SERVO_ONE_DEG = 66.3;
    public static double EXIT_HEIGHT_AT_SERVO_ZERO_MM = 358.505;
    public static double EXIT_HEIGHT_AT_SERVO_ONE_MM = 311.757;
    public static double EXIT_OFFSET_AT_SERVO_ZERO_MM = 59.47;
    public static double EXIT_OFFSET_AT_SERVO_ONE_MM = 53.725;
    public static double PASS_THROUGH_HEIGHT_OFFSET_IN = 0.0;

    private Physics() {}

    public static double launchAngleForServo(double servo) {
        if (!Double.isFinite(servo) || servo < 0 || servo > 1) return Double.NaN;
        return LAUNCH_AT_SERVO_ZERO_DEG + servo * (LAUNCH_AT_SERVO_ONE_DEG - LAUNCH_AT_SERVO_ZERO_DEG);
    }

    public static double hoodForLaunchAngle(double launchAngleDeg) {
        if (!Double.isFinite(launchAngleDeg)) return Double.NaN;
        double angleRange = LAUNCH_AT_SERVO_ZERO_DEG - LAUNCH_AT_SERVO_ONE_DEG;
        if (!Double.isFinite(angleRange) || Math.abs(angleRange) < 0.000001) return Double.NaN;
        return (LAUNCH_AT_SERVO_ZERO_DEG - launchAngleDeg) / angleRange;
    }

    public static double exitHeightForServo(double servo) {
        if (!Double.isFinite(servo) || servo < 0 || servo > 1) return Double.NaN;
        double heightMm = EXIT_HEIGHT_AT_SERVO_ZERO_MM
                + servo * (EXIT_HEIGHT_AT_SERVO_ONE_MM - EXIT_HEIGHT_AT_SERVO_ZERO_MM);
        return heightMm / 25.4;
    }

    public static double physicalPitchForServo(double servo) {
        return launchAngleForServo(servo);
    }

    public static double exitHeightIn(double physicalPitchDeg) {
        return exitHeightForServo(hoodForLaunchAngle(physicalPitchDeg));
    }

    private static double requiredAngle(double range, double rise, double entryDeg) {
        if (!(range > 0) || !Double.isFinite(range) || !Double.isFinite(rise)
                || !Double.isFinite(entryDeg) || Math.abs(entryDeg) >= 90) return Double.NaN;
        return Math.toDegrees(Math.atan(2 * rise / range - Math.tan(Math.toRadians(entryDeg))));
    }

    public static Shot solve(double distanceIn, double exitHeightIn, double goalHeightIn, double entryAngleDeg) {
        double angle = requiredAngle(distanceIn, goalHeightIn - exitHeightIn, entryAngleDeg);
        return solveAtLaunchAngle(distanceIn, exitHeightIn, goalHeightIn, angle);
    }

    public static Shot solveAtLaunchAngle(double distanceIn, double exitHeightIn,
                                          double goalHeightIn, double launchAngleDeg) {
        return trajectory(distanceIn, goalHeightIn - exitHeightIn, launchAngleDeg,
                Double.NaN, false, Double.NaN);
    }

    private static Shot trajectory(double range, double rise, double angleDeg,
                                   double servo, boolean limited, double requestedDeg) {
        if (!(range > 0) || !Double.isFinite(range) || !Double.isFinite(rise)
                || !(angleDeg > 0 && angleDeg < 90)) return Shot.invalid();
        double slope = Math.tan(Math.toRadians(angleDeg));
        double gravityFall = range * slope - rise;
        if (!(gravityFall > 0)) return Shot.invalid();
        double time = Math.sqrt(2 * gravityFall / GRAVITY);
        double vx = range / time;
        double vy = vx * slope;
        double speed = Math.hypot(vx, vy);
        if (!Double.isFinite(speed) || !(speed > 0) || !Double.isFinite(time)) return Shot.invalid();
        double entry = Math.toDegrees(Math.atan2(vy - GRAVITY * time, vx));
        double pitch = Double.isFinite(servo) ? angleDeg : Double.NaN;
        return new Shot(true, angleDeg, speed, time, pitch, servo, entry, limited, requestedDeg);
    }

    public static Shot solveForLauncher(double distanceIn, double goalHeightIn, double desiredEntryAngleDeg) {
        return solveForLauncher(distanceIn, distanceIn, goalHeightIn, desiredEntryAngleDeg);
    }

    public static Shot solveForLauncher(double distanceIn, double faceDistanceIn,
                                        double goalHeightIn, double desiredEntryAngleDeg) {
        if (!(faceDistanceIn > 0) || faceDistanceIn > distanceIn + 0.001) return Shot.invalid();
        return solveHood(distanceIn, 0, goalHeightIn, desiredEntryAngleDeg);
    }

    private static double clipServo(double value) {
        return Math.max(0, Math.min(1, value));
    }

    public static double exitOffsetForServo(double servo) {
        if (!Double.isFinite(servo) || servo < 0 || servo > 1) return Double.NaN;
        return (EXIT_OFFSET_AT_SERVO_ZERO_MM
                + servo * (EXIT_OFFSET_AT_SERVO_ONE_MM - EXIT_OFFSET_AT_SERVO_ZERO_MM)) / 25.4;
    }

    private static double releaseRange(double forward, double lateral, double servo) {
        double along = forward - exitOffsetForServo(servo);
        if (lateral == 0 && forward >= 0 && along <= 0) return Double.NaN;
        return Math.hypot(along, lateral);
    }

    private static Shot solveHood(double forward, double lateral, double goal, double entry) {
        if (!(LAUNCH_AT_SERVO_ZERO_DEG > LAUNCH_AT_SERVO_ONE_DEG)) return Shot.invalid();
        double servo = 0.5;
        for (int i = 0; i < 16; i++) {
            double range = releaseRange(forward, lateral, servo);
            double rise = goal - exitHeightForServo(servo);
            double requested = requiredAngle(range, rise, entry);
            double raw = hoodForLaunchAngle(requested);
            if (!Double.isFinite(raw)) return Shot.invalid();
            double next = clipServo(raw);
            if (Math.abs(next - servo) < 1e-9) {
                boolean limited = raw < 0 || raw > 1;
                return trajectory(releaseRange(forward, lateral, next), goal - exitHeightForServo(next),
                        launchAngleForServo(next), next, limited, requested);
            }
            servo = next;
        }
        return Shot.invalid();
    }

    public static double idealFlywheelRpm(double ballSpeedInPerSec) {
        if (!Double.isFinite(ballSpeedInPerSec) || ballSpeedInPerSec <= 0
                || !Double.isFinite(WHEEL_DIAMETER_MM) || WHEEL_DIAMETER_MM <= 0) return Double.NaN;
        return ballSpeedInPerSec * 60.0 * 25.4 / (Math.PI * WHEEL_DIAMETER_MM);
    }

    public static double estimatedFlywheelRpm(double ballSpeedInPerSec) {
        double idealRpm = idealFlywheelRpm(ballSpeedInPerSec);
        if (!Double.isFinite(idealRpm)
                || !Double.isFinite(BALL_SPEED_FRACTION) || BALL_SPEED_FRACTION <= 0) return Double.NaN;
        return idealRpm / BALL_SPEED_FRACTION;
    }

    public static final class Shot {
        public final boolean valid;
        public final double angleDeg;
        public final double ballSpeedInPerSec;
        public final double flightTimeSec;
        public final double physicalPitchDeg;
        public final double hoodServo;
        public final double entryAngleDeg;
        public final boolean angleLimited;
        public final double requestedAngleDeg;

        private Shot(boolean valid, double angleDeg, double ballSpeedInPerSec,
                     double flightTimeSec, double physicalPitchDeg, double hoodServo,
                     double entryAngleDeg, boolean angleLimited, double requestedAngleDeg) {
            this.valid = valid;
            this.angleDeg = angleDeg;
            this.ballSpeedInPerSec = ballSpeedInPerSec;
            this.flightTimeSec = flightTimeSec;
            this.physicalPitchDeg = physicalPitchDeg;
            this.hoodServo = hoodServo;
            this.entryAngleDeg = entryAngleDeg;
            this.angleLimited = angleLimited;
            this.requestedAngleDeg = requestedAngleDeg;
        }

        private static Shot invalid() {
            return new Shot(false, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, false, Double.NaN);
        }
    }

    public static double PREFERRED_RPM = 3000;
    public static double TPS_A = 0.0128187;
    public static double TPS_B = -5.12818;
    public static double TPS_C = 1908.8372;
    public static volatile double RPM_MULTIPLIER = 1.15;
    public static final double MOTOR_REVS_PER_FLYWHEEL_REV = 3.0 / 2.0;

    public static double velocityToMotorTicks(double velocityInPerSec) {
        if (!Double.isFinite(velocityInPerSec) || velocityInPerSec <= 0) return Double.NaN;
        double tps = (TPS_A * velocityInPerSec + TPS_B) * velocityInPerSec + TPS_C;
        tps *= RPM_MULTIPLIER;
        return Double.isFinite(tps) && tps > 0 ? tps : Double.NaN;
    }

    public static double motorTicksToFlywheelRPM(double tps, double cpr) {
        if (!Double.isFinite(cpr) || cpr <= 0 || !Double.isFinite(tps) || tps < 0) return Double.NaN;
        return tps * 60.0 / (cpr * MOTOR_REVS_PER_FLYWHEEL_REV);
    }

    public static final double GOAL_HEIGHT_IN = 59.59;
    public static final double MAX_RPM = 6000;

    public static final class Solution {
        public Shot shot;
        public double rangeIn = Double.NaN;
        public double hood = Double.NaN;
        public double targetTPS = Double.NaN;
        public boolean extrapolated;
        public double rpm = Double.NaN;
    }

    public static double distanceToGoal(double x, double y, double headingDeg,
                                        double offsetX, double offsetY, double goalX, double goalY) {
        double heading = Math.toRadians(headingDeg);
        double cos = Math.cos(heading), sin = Math.sin(heading);
        return Math.hypot(goalX - x - offsetX * cos + offsetY * sin,
                goalY - y - offsetX * sin - offsetY * cos);
    }

    public static double limitRPM(double rpm) {
        return Double.isFinite(rpm) && rpm > 0 ? Math.min(rpm, MAX_RPM) : 0;
    }

    public static double DEFAULT_ENTRY_DEG = -40.0;

    public static Solution solveUndershooter(double distance) {
        return solveUndershooter(distance, DEFAULT_ENTRY_DEG);
    }

    public static Solution solveUndershooter(double distance, double entryAngleDeg) {
        return solveUndershooter(distance, entryAngleDeg, 28.0);
    }

    public static Solution solveUndershooter(double distance, double entryAngleDeg, double cpr) {
        if (!Double.isFinite(distance) || distance <= 0) return new Solution();
        return solveFromPivot(distance, 0, entryAngleDeg, cpr);
    }

    public static Solution solveUndershooterFromPose(double x, double y, double headingDeg,
                                                     double offsetX, double offsetY, double goalX, double goalY,
                                                     double turretDeg, double entryAngleDeg, double cpr) {
        double heading = Math.toRadians(headingDeg);
        double dx = goalX - x - offsetX * Math.cos(heading) + offsetY * Math.sin(heading);
        double dy = goalY - y - offsetX * Math.sin(heading) - offsetY * Math.cos(heading);
        double aim = Math.toRadians(headingDeg + turretDeg);
        double forward = dx * Math.cos(aim) + dy * Math.sin(aim);
        double lateral = dy * Math.cos(aim) - dx * Math.sin(aim);
        return solveFromPivot(forward, lateral, entryAngleDeg, cpr);
    }

    private static Solution solveFromPivot(double forward, double lateral, double entryAngleDeg, double cpr) {
        Solution result = new Solution();
        double targetHeight = GOAL_HEIGHT_IN + PASS_THROUGH_HEIGHT_OFFSET_IN;
        if (!Double.isFinite(targetHeight) || !(Math.hypot(forward, lateral) > 0)) return result;
        Shot shot = solveHood(forward, lateral, targetHeight, entryAngleDeg);
        if (!shot.valid) return result;
        result.rangeIn = releaseRange(forward, lateral, shot.hoodServo);
        double speed = shot.ballSpeedInPerSec;
        double tps = velocityToMotorTicks(speed);
        double rpm = motorTicksToFlywheelRPM(tps, cpr);
        result.shot = shot;
        result.targetTPS = tps;
        result.extrapolated = speed < 186.26 || speed > 444.26;
        result.hood = shot.hoodServo;
        if (Double.isFinite(rpm) && rpm > 0 && rpm <= MAX_RPM) result.rpm = rpm;
        return result;
    }
}

package org.firstinspires.ftc.teamcode.Core;

public final class Physics {

    private static final double GRAVITY = 386.09;
    private static final double WHEEL_DIAMETER_MM = 96.0;
    private static final double BALL_SPEED_FRACTION = 0.70;
    private static final double HOOD_CORRECTION_START_IN = 44.0;
    private static final double HOOD_CORRECTION_PER_IN = 0.003;

    private static final double LAUNCH_AT_SERVO_ZERO_DEG = 72.0;
    private static final double LAUNCH_AT_SERVO_ONE_DEG = 38.5;

    private static final double PITCH_AT_SERVO_ZERO_DEG = 18.0;
    private static final double PITCH_AT_SERVO_078_DEG = 45.0;
    private static final double SERVO_AT_45_DEG = 0.78;
    private static final double EXIT_HEIGHT_AT_18_MM = 355.491;
    private static final double EXIT_HEIGHT_AT_45_MM = 388.268;

    private Physics() {
    }

    public static double launchAngleForServo(double servo) {
        if (!Double.isFinite(servo) || servo < 0 || servo > 1) {
            return Double.NaN;
        }
        return LAUNCH_AT_SERVO_ZERO_DEG
                + servo * (LAUNCH_AT_SERVO_ONE_DEG - LAUNCH_AT_SERVO_ZERO_DEG);
    }

    public static double hoodForLaunchAngle(double launchAngleDeg) {
        if (!Double.isFinite(launchAngleDeg)) {
            return Double.NaN;
        }
        return (LAUNCH_AT_SERVO_ZERO_DEG - launchAngleDeg)
                / (LAUNCH_AT_SERVO_ZERO_DEG - LAUNCH_AT_SERVO_ONE_DEG);
    }

    public static double physicalPitchForServo(double servo) {
        if (!Double.isFinite(servo) || servo < 0 || servo > 1) {
            return Double.NaN;
        }
        return PITCH_AT_SERVO_ZERO_DEG
                + (servo / SERVO_AT_45_DEG)
                * (PITCH_AT_SERVO_078_DEG - PITCH_AT_SERVO_ZERO_DEG);
    }

    public static double exitHeightIn(double physicalPitchDeg) {
        if (!Double.isFinite(physicalPitchDeg)) {
            return Double.NaN;
        }
        double heightMm = EXIT_HEIGHT_AT_18_MM
                + (physicalPitchDeg - PITCH_AT_SERVO_ZERO_DEG)
                * (EXIT_HEIGHT_AT_45_MM - EXIT_HEIGHT_AT_18_MM)
                / (PITCH_AT_SERVO_078_DEG - PITCH_AT_SERVO_ZERO_DEG);
        return heightMm / 25.4;
    }

    public static double exitHeightForServo(double servo) {
        return exitHeightIn(physicalPitchForServo(servo));
    }

    public static Shot solve(double distanceIn, double exitHeightIn,
                             double goalHeightIn, double entryAngleDeg) {
        if (!Double.isFinite(distanceIn) || !Double.isFinite(exitHeightIn)
                || !Double.isFinite(goalHeightIn) || !Double.isFinite(entryAngleDeg)
                || distanceIn <= 0 || Math.abs(entryAngleDeg) >= 89.9) {
            return Shot.invalid();
        }

        double y = goalHeightIn - exitHeightIn;
        double entrySlope = Math.tan(Math.toRadians(entryAngleDeg));
        double angleDeg = Math.toDegrees(Math.atan2(2.0 * y - distanceIn * entrySlope,
                distanceIn));

        return solveAtLaunchAngle(distanceIn, exitHeightIn, goalHeightIn, angleDeg);
    }

    public static Shot solveAtLaunchAngle(double distanceIn, double exitHeightIn,
                                          double goalHeightIn, double launchAngleDeg) {
        if (!Double.isFinite(distanceIn) || !Double.isFinite(exitHeightIn)
                || !Double.isFinite(goalHeightIn) || !Double.isFinite(launchAngleDeg)
                || distanceIn <= 0 || launchAngleDeg <= 0 || launchAngleDeg >= 89.9) {
            return Shot.invalid();
        }

        double a = Math.toRadians(launchAngleDeg);
        double cos = Math.cos(a);
        double y = goalHeightIn - exitHeightIn;
        double riseMargin = distanceIn * Math.tan(a) - y;
        if (riseMargin <= 0) {
            return Shot.invalid();
        }

        double speedSquared = GRAVITY * distanceIn * distanceIn
                / (2.0 * cos * cos * riseMargin);
        if (!Double.isFinite(speedSquared) || speedSquared <= 0) {
            return Shot.invalid();
        }

        double speed = Math.sqrt(speedSquared);
        double time = distanceIn / (speed * cos);
        double vx = speed * cos;
        double vyAtGoal = speed * Math.sin(a) - GRAVITY * time;
        double actualEntryDeg = Math.toDegrees(Math.atan2(vyAtGoal, vx));

        return new Shot(true, launchAngleDeg, speed, time, Double.NaN,
                Double.NaN, actualEntryDeg, false, Double.NaN);
    }

    public static Shot solveForLauncher(double distanceIn, double goalHeightIn,
                                        double desiredEntryAngleDeg) {
        return solveForLauncher(distanceIn, distanceIn, goalHeightIn, desiredEntryAngleDeg);
    }

    public static Shot solveForLauncher(double distanceIn, double faceDistanceIn,
                                        double goalHeightIn, double desiredEntryAngleDeg) {
        if (!Double.isFinite(distanceIn) || distanceIn <= 0
                || !Double.isFinite(faceDistanceIn) || faceDistanceIn <= 0
                || faceDistanceIn > distanceIn + 0.001
                || !Double.isFinite(goalHeightIn)
                || !Double.isFinite(desiredEntryAngleDeg)) {
            return Shot.invalid();
        }

        double servo = 0.5;
        for (int i = 0; i < 40; i++) {
            Shot requested = solve(distanceIn, exitHeightForServo(servo),
                    goalHeightIn, desiredEntryAngleDeg);
            if (!requested.valid) {
                return Shot.invalid();
            }

            double requestedServo = hoodForLaunchAngle(requested.angleDeg);
            if (!Double.isFinite(requestedServo)) {
                return Shot.invalid();
            }

            double nextServo = Math.max(0.0, Math.min(1.0, requestedServo));
            if (Math.abs(nextServo - servo) < 0.00001) {
                servo = nextServo;
                break;
            }
            servo = nextServo;
        }

        Shot requested = solve(distanceIn, exitHeightForServo(servo),
                goalHeightIn, desiredEntryAngleDeg);
        if (!requested.valid) {
            return Shot.invalid();
        }
        double requestedAngle = requested.angleDeg;
        double requestedServo = hoodForLaunchAngle(requestedAngle);
        servo = Math.max(0.0, Math.min(1.0, requestedServo));
        boolean limited = requestedServo < 0.0 || requestedServo > 1.0;

        double additionalHood = HOOD_CORRECTION_PER_IN
                * Math.max(0.0, faceDistanceIn - HOOD_CORRECTION_START_IN);
        servo = Math.min(1.0, servo + additionalHood);

        double launchAngle = launchAngleForServo(servo);
        Shot trajectory = solveAtLaunchAngle(distanceIn, exitHeightForServo(servo),
                goalHeightIn, launchAngle);
        if (!trajectory.valid) {
            return Shot.invalid();
        }

        return new Shot(true, launchAngle, trajectory.ballSpeedInPerSec,
                trajectory.flightTimeSec, physicalPitchForServo(servo), servo,
                trajectory.entryAngleDeg, limited, requestedAngle);
    }

    public static double idealFlywheelRpm(double ballSpeedInPerSec) {
        if (!Double.isFinite(ballSpeedInPerSec) || ballSpeedInPerSec <= 0) {
            return Double.NaN;
        }
        return ballSpeedInPerSec * 60.0 * 25.4 / (Math.PI * WHEEL_DIAMETER_MM);
    }

    public static double estimatedFlywheelRpm(double ballSpeedInPerSec) {
        double idealRpm = idealFlywheelRpm(ballSpeedInPerSec);
        return Double.isFinite(idealRpm) ? idealRpm / BALL_SPEED_FRACTION : Double.NaN;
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
            return new Shot(false, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, false, Double.NaN);
        }
    }
}

package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.util.InterpLUT;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.Pinpoint;
import org.firstinspires.ftc.teamcode.Core.RobotSettings;

@Config
public class PositionFSM {

    public enum State {
        IN_RANGE,
        OUT_OF_RANGE
    }

    public static double TURRET_X = 0;
    public static double TURRET_Y = 0;
    public static double TURRET_TRIM = 0;
    public static double OUT_OF_RANGE_TOLERANCE = 5;

    public static int RECOVERY_READS = 2;
    public static double MAX_ROBOT_SPEED = 100;
    public static double MAX_TURN_SPEED = 720;
    public static double POSITION_SLACK = 3;
    public static double HEADING_SLACK = 12;


    public static final double[] DISTANCES = {38.5, 42.5, 46.0, 51.25, 55.0, 58.5};
    public static final double[] RPMS = {1550, 1600, 1600, 1660, 1750, 1675};
    public static final double[] HOOD_POSITIONS = {0.35, 0.46, 0.48, 0.54, 0.67, 0.67};
    public static final double[] PITCH_REDUCTION_FACTORS = {0.0017, 0.0018, 0.0011, 0.0009, 0.0013, 0.0010};


    private final Pinpoint pinpoint;
    private final Logger logger;
    private final RobotSettings.Alliance alliance;

    private RobotSettings.Cell cell;

    private InterpLUT rpmMap;
    private InterpLUT hoodMap;
    private InterpLUT pitchReductionMap;

    private State state = State.IN_RANGE;

    private double goalX = 0;
    private double goalY = 0;
    private double distance = 0;
    private double robotBearing = 0;
    private double turretTarget = 0;
    private double targetRPM = 0;
    private double hoodTarget = 0;
    private double pitchReductionFactor = 0;

    private boolean usingBackEnd = true;
    private boolean firstUpdate = true;

    private boolean trackingValid = false;
    private boolean hasTrustedPose = false;
    private boolean recovering = false;

    private int recoveryGoodReads = 0;

    private double trustedX;
    private double trustedY;
    private double trustedHeading;

    private double recoveryX;
    private double recoveryY;
    private double recoveryHeading;

    private final ElapsedTime sinceTrustedPose = new ElapsedTime();
    private final ElapsedTime sinceRecoveryRead = new ElapsedTime();

    private String trackingStatus = "WAITING FOR START POSE";

    public PositionFSM(Pinpoint pinpoint, RobotSettings settings, Logger logger) {
        this.pinpoint = pinpoint;
        this.logger = logger;
        alliance = settings.alliance;
        cell = alliance.startUpCell();

        buildMaps();
    }

    public void buildMaps() {
        if (DISTANCES.length < 2
                || DISTANCES.length != RPMS.length
                || DISTANCES.length != HOOD_POSITIONS.length
                || DISTANCES.length != PITCH_REDUCTION_FACTORS.length) {

            throw new IllegalArgumentException(
                    "PositionFSM tables need at least 2 points and matching distance, RPM, hood, and pitch reduction arrays"
            );
        }

        for (int i = 1; i < DISTANCES.length; i++) {
            if (DISTANCES[i] <= DISTANCES[i - 1]) {
                throw new IllegalArgumentException(
                        "PositionFSM DISTANCES have to go up, check point " + i
                );
            }
        }

        rpmMap = new InterpLUT();
        hoodMap = new InterpLUT();
        pitchReductionMap = new InterpLUT();

        for (int i = 0; i < DISTANCES.length; i++) {
            rpmMap.add(DISTANCES[i], RPMS[i]);
            hoodMap.add(DISTANCES[i], HOOD_POSITIONS[i]);
            pitchReductionMap.add(DISTANCES[i], PITCH_REDUCTION_FACTORS[i]);
        }

        rpmMap.createLUT();
        hoodMap.createLUT();
        pitchReductionMap.createLUT();
    }

    public void updateState() {
        trackingValid = false;

        try {
            pinpoint.update();
        } catch (RuntimeException e) {
            rejectPose("PINPOINT READ FAILED");
            return;
        }

        if (!pinpoint.positionSet()) {
            trackingStatus = "WAITING FOR START POSE";
            return;
        }

        if (!"READY".equals(pinpoint.getStatus())) {
            rejectPose("PINPOINT " + pinpoint.getStatus());
            return;
        }

        double x = pinpoint.getX();
        double y = pinpoint.getY();
        double headingDeg = pinpoint.getHeading();

        if (!Double.isFinite(x)
                || !Double.isFinite(y)
                || !Double.isFinite(headingDeg)
                || Math.abs(x) > 72
                || Math.abs(y) > 72) {

            rejectPose("INVALID POSE");
            return;
        }

        headingDeg = wrap180(headingDeg);

        if (hasTrustedPose && !plausible(
                x,
                y,
                headingDeg,
                trustedX,
                trustedY,
                trustedHeading,
                sinceTrustedPose.seconds())) {

            rejectPose("POSE JUMP REJECTED");
            return;
        }

        if (recovering) {
            if (recoveryGoodReads > 0 && !plausible(
                    x,
                    y,
                    headingDeg,
                    recoveryX,
                    recoveryY,
                    recoveryHeading,
                    sinceRecoveryRead.seconds())) {

                rejectPose("INCONSISTENT RECOVERY POSE");
                return;
            }

            recoveryX = x;
            recoveryY = y;
            recoveryHeading = headingDeg;
            recoveryGoodReads++;

            sinceRecoveryRead.reset();

            if (recoveryGoodReads < Math.max(1, RECOVERY_READS)) {
                trackingStatus = "VERIFYING RECOVERY";
                return;
            }
        }

        trustedX = x;
        trustedY = y;
        trustedHeading = headingDeg;

        hasTrustedPose = true;
        recovering = false;
        recoveryGoodReads = 0;

        sinceTrustedPose.reset();

        double heading = Math.toRadians(headingDeg);

        double turretX = x
                + TURRET_X * Math.cos(heading)
                - TURRET_Y * Math.sin(heading);

        double turretY = y
                + TURRET_X * Math.sin(heading)
                + TURRET_Y * Math.cos(heading);

        Pose2D goal = alliance.getCell(cell);

        goalX = goal.getX(DistanceUnit.INCH);
        goalY = goal.getY(DistanceUnit.INCH);

        double dx = goalX - turretX;
        double dy = goalY - turretY;

        distance = Math.hypot(dx, dy);

        double fieldBearing = Math.toDegrees(Math.atan2(dy, dx));
        robotBearing = wrap180(fieldBearing - headingDeg);

        double t = robotBearing - 180 + TURRET_TRIM;

        while (t > 0) {
            t -= 360;
        }

        while (t <= -360) {
            t += 360;
        }

        double lo = TurretFSM.minTarget();
        double hi = TurretFSM.maxTarget();

        if (t >= lo && t <= hi) {
            turretTarget = t;
            state = State.IN_RANGE;
            usingBackEnd = (hi - t) < (t - lo);
        } else {
            double toBack = Math.abs(wrap180(t - hi));
            double toRight = Math.abs(wrap180(t - lo));

            if (firstUpdate) {
                usingBackEnd = toBack <= toRight;
            }

            turretTarget = usingBackEnd ? hi : lo;

            double miss = usingBackEnd ? toBack : toRight;

            state = miss > OUT_OF_RANGE_TOLERANCE
                    ? State.OUT_OF_RANGE
                    : State.IN_RANGE;
        }

        firstUpdate = false;

        double first = DISTANCES[0];
        double last = DISTANCES[DISTANCES.length - 1];

        double d = Range.clip(
                distance,
                first + 0.001,
                last - 0.001
        );

        targetRPM = rpmMap.get(d);
        hoodTarget = hoodMap.get(d);
        pitchReductionFactor = pitchReductionMap.get(d);

        trackingValid = true;

        trackingStatus = state == State.OUT_OF_RANGE
                ? "OUT OF RANGE - TURN ROBOT"
                : "TRACKING";
    }

    private void rejectPose(String reason) {
        recovering = true;
        recoveryGoodReads = 0;
        trackingStatus = reason + " - WAITING FOR GOOD POSE";
    }

    private boolean plausible(
            double x,
            double y,
            double heading,
            double oldX,
            double oldY,
            double oldHeading,
            double dt) {

        dt = Math.max(0, dt);

        double maxDistance = POSITION_SLACK + MAX_ROBOT_SPEED * dt;
        double maxTurn = HEADING_SLACK + MAX_TURN_SPEED * dt;

        return Math.hypot(x - oldX, y - oldY) <= maxDistance
                && Math.abs(wrap180(heading - oldHeading)) <= maxTurn;
    }

    private static double wrap180(double angle) {
        angle %= 360.0;

        if (angle > 180) {
            angle -= 360;
        }

        if (angle <= -180) {
            angle += 360;
        }

        return angle;
    }

    public boolean isTrackingValid() {
        return trackingValid;
    }

    public String getTrackingStatus() {
        return trackingStatus;
    }

    public void switchCell() {
        cell = cell.other();
    }

    public void setCell(RobotSettings.Cell cell) {
        this.cell = cell;
    }

    public RobotSettings.Cell getCell() {
        return cell;
    }

    public boolean OUT_OF_RANGE() {
        return !trackingValid || state == State.OUT_OF_RANGE;
    }

    public double getDistance() {
        return distance;
    }

    public double getTurretTarget() {
        return turretTarget;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getHoodTarget() {
        return hoodTarget;
    }

    public double getPitchReductionFactor() {
        return pitchReductionFactor;
    }

    public void log() {
        logger.log(
                "<font color='yellow'>----------POSITION----------</font>",
                "",
                Logger.LogLevels.PRODUCTION
        );

        logger.log(
                "Position state",
                !trackingValid
                        ? "<font color='red'>" + trackingStatus + "</font>"
                        : state == State.OUT_OF_RANGE
                        ? "<font color='orange'>OUT OF RANGE, turn the robot</font>"
                        : "in range",
                Logger.LogLevels.PRODUCTION
        );

        logger.log(
                "Aiming at",
                alliance + " " + cell + " cell",
                Logger.LogLevels.PRODUCTION
        );

        if (pinpoint.getJumpCount() > 0) {
            logger.log(
                    "<b><font color='red'>PINPOINT JUMPED</font></b>",
                    pinpoint.getJumpCount()
                            + "x, last "
                            + pinpoint.getLastJump()
                            + (trackingValid
                            ? ", tracking valid"
                            : ", " + trackingStatus),
                    Logger.LogLevels.PRODUCTION
            );
        }

        logger.log(
                "Goal distance",
                String.format("%.1f in", distance),
                Logger.LogLevels.PRODUCTION
        );

        logger.log(
                "<b><font color='purple'>Pinpoint X</font></b>",
                String.format("%.1f", pinpoint.getX()),
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "<b><font color='purple'>Pinpoint Y</font></b>",
                String.format("%.1f", pinpoint.getY()),
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "<b><font color='purple'>Pinpoint Heading</font></b>",
                String.format("%.1f", pinpoint.getHeading()),
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "<b><font color='purple'>Pinpoint status</font></b>",
                pinpoint.getStatus(),
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "<b><font color='purple'>Start pose sent</font></b>",
                pinpoint.getTimesSent() + "x",
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "Goal x / y",
                String.format("%.1f / %.1f", goalX, goalY),
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "Goal bearing (robot)",
                String.format("%.1f", robotBearing),
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "Turret target from position",
                String.format("%.1f", turretTarget),
                Logger.LogLevels.DEBUG
        );

        logger.log(
                "Table RPM / hood / pitch reduction",
                String.format(
                        "%.0f / %.3f / %.5f",
                        targetRPM,
                        hoodTarget,
                        pitchReductionFactor
                ),
                Logger.LogLevels.DEBUG
        );
    }
}

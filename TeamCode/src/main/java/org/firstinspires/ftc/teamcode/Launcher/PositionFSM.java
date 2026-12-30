package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.Physics;
import org.firstinspires.ftc.teamcode.Core.Pinpoint;
import org.firstinspires.ftc.teamcode.Core.RobotSettings;

@Config
public class PositionFSM {

    public enum State {
        IN_RANGE,
        OUT_OF_RANGE
    }

    public static double TURRET_X = -34.0 / 25.4;;
    public static double TURRET_Y = 0;
    public static double TURRET_TRIM = 0;

    public static double OUT_OF_RANGE_TOLERANCE = 5;
    public static double CELL_SWITCH_MARGIN_IN = 2.0;

    public static double GOAL_HEIGHT_IN = 1426.00983 / 25.4;

    public static double ENTRY_ANGLE_DEG = 15.0;
    public static double SIDE_ENTRY_ANGLE_DEG = -10.5;

    public static double STRAIGHT_ZONE_HALF_WIDTH_IN = 12.0;
    public static double SIDE_BLEND_END_IN = 46.0;

    public static double MAX_AUTO_RPM = 4000;

    private final Pinpoint pinpoint;
    private final Logger logger;
    private final RobotSettings.Alliance alliance;

    private RobotSettings.Cell cell;
    private RobotSettings.Cell lastFieldHalf;

    private State state = State.IN_RANGE;

    private double goalX = 0;
    private double goalY = 0;
    private double distance = 0;

    private double robotBearing = 0;
    private double turretTarget = 0;

    private double targetRPM = 0;
    private double hoodTarget = 1.0;

    private double sideOffsetIn = 0;
    private double approachAngleDeg = 0;

    private double requestedEntryAngle = Double.NaN;
    private double actualEntryAngle = Double.NaN;
    private double launchAngle = Double.NaN;

    private boolean firstUpdate = true;
    private boolean trackingValid = false;
    private boolean shotValid = false;
    private boolean angleLimited = false;

    private String trackingStatus = "WAITING FOR START POSE";
    private String physicsStatus = "WAITING FOR TRACKING";
    private String entryMode = "STRAIGHT";

    public PositionFSM(Pinpoint pinpoint, RobotSettings settings, Logger logger) {
        this.pinpoint = pinpoint;
        this.logger = logger;

        alliance = settings.alliance;
        cell = alliance.startUpCell();
    }

    public void updateState() {
        updateState(Double.NaN);
    }

    public void updateState(double currentTurretAngle) {

        trackingValid = false;
        shotValid = false;
        targetRPM = 0;

        pinpoint.update();

        if (!pinpoint.positionSet()) {
            trackingStatus = "WAITING FOR START POSE";
            physicsStatus = "NO TRACKING";
            return;
        }

        if (!pinpoint.isPoseValid()) {
            trackingStatus = "PINPOINT " + pinpoint.getStatus();
            physicsStatus = "NO TRACKING";
            return;
        }

        double x = pinpoint.getX();
        double y = pinpoint.getY();
        double headingDeg = wrap180(pinpoint.getHeading());
        double heading = Math.toRadians(headingDeg);

        double turretX = x + TURRET_X * Math.cos(heading) - TURRET_Y * Math.sin(heading);
        double turretY = y + TURRET_X * Math.sin(heading) + TURRET_Y * Math.cos(heading);

        // Automatic cell switching
        double margin = Math.max(0.0, CELL_SWITCH_MARGIN_IN);

        RobotSettings.Cell newHalf = lastFieldHalf;

        if (x < -margin) {
            newHalf = RobotSettings.Cell.AUDIENCE_SIDE;
        } else if (x > margin) {
            newHalf = RobotSettings.Cell.FAR_SIDE;
        }

        if (newHalf != null && newHalf != lastFieldHalf) {
            cell = newHalf;
            lastFieldHalf = newHalf;
        }

        Pose2D goal = alliance.getCell(cell);

        goalX = goal.getX(DistanceUnit.INCH);
        goalY = goal.getY(DistanceUnit.INCH);

        double dx = goalX - turretX;
        double dy = goalY - turretY;

        distance = Math.hypot(dx, dy);

        double fieldBearing = Math.toDegrees(Math.atan2(dy, dx));

        robotBearing = wrap180(fieldBearing - headingDeg);

        // Continuous turret tracking
        double t = wrap180(robotBearing + TURRET_TRIM);

        double reference = firstUpdate
                ? (Double.isFinite(currentTurretAngle) ? currentTurretAngle : 0.0)
                : turretTarget;

        double newTarget = reference + wrap180(t - reference);

        // Reverse immediately when the requested bearing crosses the limit
        if (newTarget >= 182.0) {
            newTarget -= 360.0;
        } else if (newTarget <= -182.0) {
            newTarget += 360.0;
        }

        turretTarget = Math.max(TurretFSM.minTarget(), Math.min(TurretFSM.maxTarget(), newTarget));

        double aimingError = Math.abs(wrap180(t - turretTarget));

        state = aimingError > OUT_OF_RANGE_TOLERANCE
                ? State.OUT_OF_RANGE : State.IN_RANGE;

        firstUpdate = false;
        trackingValid = true;

        trackingStatus = state == State.OUT_OF_RANGE ? "OUT OF RANGE - TURN ROBOT" : "TRACKING";

        updatePhysics(dx, dy);
    }

    private void updatePhysics(double dx, double dy) {

        shotValid = false;
        targetRPM = 0;
        angleLimited = false;
        actualEntryAngle = Double.NaN;
        launchAngle = Double.NaN;

        double faceDistanceIn = Math.min(distance, Math.max(0.001, Math.abs(dx)));

        sideOffsetIn = Math.abs(dy);
        approachAngleDeg = Math.toDegrees(Math.atan2(sideOffsetIn, faceDistanceIn));

        double startSideIn = Math.max(0.0, STRAIGHT_ZONE_HALF_WIDTH_IN);
        double endSideIn = Math.max(startSideIn + 0.001, SIDE_BLEND_END_IN);

        double blend = smoothStep((sideOffsetIn - startSideIn) / (endSideIn - startSideIn));

        requestedEntryAngle = ENTRY_ANGLE_DEG + (SIDE_ENTRY_ANGLE_DEG - ENTRY_ANGLE_DEG) * blend;

        entryMode = sideOffsetIn <= startSideIn ? "STRAIGHT" : sideOffsetIn >= endSideIn ? "SIDE" : "BLEND";

        Physics.Shot shot = Physics.solveForLauncher(distance, faceDistanceIn, GOAL_HEIGHT_IN, requestedEntryAngle);

        if (!shot.valid) {
            physicsStatus = "NO VALID TRAJECTORY";
            return;
        }

        angleLimited = shot.angleLimited;
        launchAngle = shot.angleDeg;
        actualEntryAngle = shot.entryAngleDeg;

        double rpm = Physics.estimatedFlywheelRpm(shot.ballSpeedInPerSec);

        if (!Double.isFinite(rpm) || rpm <= 0 || rpm > MAX_AUTO_RPM) {
            physicsStatus = "RPM OUT OF RANGE";
            return;
        }

        if (!Double.isFinite(shot.hoodServo) || shot.hoodServo < 0 || shot.hoodServo > 1) {
            physicsStatus = "HOOD OUT OF RANGE";
            return;
        }

        targetRPM = rpm;
        hoodTarget = shot.hoodServo;

        shotValid = true;

        physicsStatus = angleLimited ? "ANGLE LIMITED" : "VALID";
    }

    private static double smoothStep(double value) {
        double t = Math.max(0.0, Math.min(1.0, value));
        return t * t * (3.0 - 2.0 * t);
    }

    private static double wrap180(double angle) {
        angle %= 360.0;

        if (angle > 180) angle -= 360;
        if (angle <= -180) angle += 360;

        return angle;
    }

    public boolean isTrackingValid() {
        return trackingValid;
    }

    public boolean isShotValid() {
        return shotValid;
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
        return !trackingValid || !shotValid || state == State.OUT_OF_RANGE;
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
        return 0.0;
    }

    public void log() {
        logger.log("<font color='yellow'>----------POSITION----------</font>", "", Logger.LogLevels.PRODUCTION);
        logger.log("Position state", trackingStatus, Logger.LogLevels.PRODUCTION);
        logger.log("Aiming at", alliance + " " + cell + " cell", Logger.LogLevels.PRODUCTION);
        logger.log("Goal distance", String.format("%.1f in", distance), Logger.LogLevels.PRODUCTION);
        logger.log("Pinpoint X", String.format("%.1f", pinpoint.getX()), Logger.LogLevels.DEBUG);
        logger.log("Pinpoint Y", String.format("%.1f", pinpoint.getY()), Logger.LogLevels.DEBUG);
        logger.log("Pinpoint Heading", String.format("%.1f", pinpoint.getHeading()), Logger.LogLevels.DEBUG);
        logger.log("Pinpoint status", pinpoint.getStatus(), Logger.LogLevels.DEBUG);
    }
}
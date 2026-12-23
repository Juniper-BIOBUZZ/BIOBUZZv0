package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.util.InterpLUT;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.Pinpoint;
import org.firstinspires.ftc.teamcode.Core.RobotSettings;

@Config
public class PositionFSM {

    public static double TURRET_X = 0;
    public static double TURRET_Y = 0;
    public static double TURRET_TRIM = 0;

    public static final double[] DISTANCES = {38.5, 42.5, 46.0, 51.25, 55.0, 58.5, 75.0, 100.0, 110.0};
    public static final double[] RPMS = {1550, 1600, 1600, 1660, 1750, 1675, 1835, 1835, 1835};
    public static final double[] HOOD_POSITIONS = {0.35, 0.46, 0.48, 0.54, 0.67, 0.67, 0.70, 0.73, 0.73};
    public static final double[] PITCH_REDUCTION_FACTORS = {0.0017, 0.0018, 0.0011, 0.0009, 0.0013, 0.0010, 0.0010, 0.0010, 0.0010};

    private final Pinpoint pinpoint;
    private final Logger logger;
    private final RobotSettings.Alliance alliance;

    private RobotSettings.Cell cell;
    private RobotSettings.AutoHive autoHive;

    private InterpLUT rpmMap;
    private InterpLUT hoodMap;
    private InterpLUT pitchReductionMap;

    private double goalX = 0;
    private double goalY = 0;
    private double distance = 0;
    private double robotBearing = 0;
    private double turretTarget = 0;
    private double targetRPM = 0;
    private double hoodTarget = 0;
    private double pitchReductionFactor = 0;

    private boolean usingBackEnd = true;
    private boolean trackingValid = false;

    private String trackingStatus = "WAITING FOR START POSE";

    public PositionFSM(Pinpoint pinpoint, RobotSettings settings, Logger logger) {
        this.pinpoint = pinpoint;
        this.logger = logger;
        alliance = settings.alliance;
        cell = settings.startPosState.getSide() == RobotSettings.StartSide.FLOWER_SIDE
                ? alliance.startUpCell().other()
                : alliance.startUpCell();
        autoHive = null;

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
            return;
        }

        double x = pinpoint.getX();
        double y = pinpoint.getY();
        double headingDeg = pinpoint.getHeading();

        if (!Double.isFinite(x)
                || !Double.isFinite(y)
                || !Double.isFinite(headingDeg)) {
            return;
        }

        headingDeg = wrap180(headingDeg);
        double heading = Math.toRadians(headingDeg);

        double turretX = x
                + TURRET_X * Math.cos(heading)
                - TURRET_Y * Math.sin(heading);

        double turretY = y
                + TURRET_X * Math.sin(heading)
                + TURRET_Y * Math.cos(heading);

        Pose2D baseGoal = alliance.getCell(cell);
        double baseX = baseGoal.getX(DistanceUnit.INCH);
        double baseY = baseGoal.getY(DistanceUnit.INCH);

        if (autoHive == RobotSettings.AutoHive.HIVE_2) {
            double offsetX = alliance == RobotSettings.Alliance.RED
                    ? -RobotSettings.SECOND_HIVE_X
                    : RobotSettings.SECOND_HIVE_X;
            double offsetY = alliance == RobotSettings.Alliance.RED
                    ? RobotSettings.SECOND_HIVE_Y
                    : -RobotSettings.SECOND_HIVE_Y;
            goalX = baseX + offsetX;
            goalY = baseY + offsetY;
        } else {
            goalX = baseX;
            goalY = baseY;
        }

        double dx = goalX - turretX;
        double dy = goalY - turretY;

        distance = Math.hypot(dx, dy);

        double fieldBearing = Math.toDegrees(Math.atan2(dy, dx));
        robotBearing = wrap180(fieldBearing - headingDeg);

        double t = wrap180(robotBearing - 180 + TURRET_TRIM);

        double lo = TurretFSM.minTarget();
        double hi = TurretFSM.maxTarget();

        if (t >= lo && t <= hi) {
            turretTarget = t;
            usingBackEnd = (hi - t) < (t - lo);
        } else {
            double toBack = Math.abs(wrap180(t - hi));
            double toRight = Math.abs(wrap180(t - lo));

            usingBackEnd = toBack <= toRight;

            turretTarget = usingBackEnd ? hi : lo;
        }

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
        trackingStatus = "TRACKING";
    }

    public void switchCell() {
        cell = cell.other();
    }

    public void setCell(RobotSettings.Cell cell) {
        this.cell = cell;
        this.autoHive = null;
    }

    public void setAutoHive(RobotSettings.AutoHive hive) {
        this.autoHive = hive;
    }

    public void setAutoHive(RobotSettings.Cell cell, RobotSettings.AutoHive hive) {
        this.cell = cell;
        this.autoHive = hive;
    }

    public void clearAutoHive() {
        this.autoHive = null;
    }

    public RobotSettings.Cell getCell() {
        return cell;
    }

    public RobotSettings.AutoHive getAutoHive() {
        return autoHive;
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

    public boolean isTrackingValid() {
        return trackingValid;
    }

    public String getTrackingStatus() {
        return trackingStatus;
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

    public void log() {
        logger.log(
                "<font color='yellow'>----------POSITION----------</font>",
                "",
                Logger.LogLevels.PRODUCTION
        );

        logger.log(
                "Position state",
                trackingValid ? "TRACKING" : "<font color='red'>" + trackingStatus + "</font>",
                Logger.LogLevels.PRODUCTION
        );

        String targetLabel = autoHive != null
                ? alliance + " " + cell + " (" + autoHive + ")"
                : alliance + " " + cell + " cell";

        logger.log(
                "Aiming at",
                targetLabel,
                Logger.LogLevels.PRODUCTION
        );

        logger.log("Goal distance", String.format("%.1f in", distance), Logger.LogLevels.PRODUCTION);
        logger.log("<b><font color='purple'>Pinpoint X</font></b>", String.format("%.1f", pinpoint.getX()), Logger.LogLevels.DEBUG);
        logger.log("<b><font color='purple'>Pinpoint Y</font></b>", String.format("%.1f", pinpoint.getY()), Logger.LogLevels.DEBUG);
        logger.log("<b><font color='purple'>Pinpoint Heading</font></b>", String.format("%.1f", pinpoint.getHeading()), Logger.LogLevels.DEBUG);
        logger.log("<b><font color='purple'>Pinpoint status</font></b>", pinpoint.getStatus(), Logger.LogLevels.DEBUG);
        logger.log("<b><font color='purple'>Start pose sent</font></b>", pinpoint.getTimesSent() + "x", Logger.LogLevels.DEBUG);
        logger.log("Goal x / y", String.format("%.1f / %.1f", goalX, goalY), Logger.LogLevels.DEBUG);
        logger.log("Goal bearing (robot)", String.format("%.1f", robotBearing), Logger.LogLevels.DEBUG);
        logger.log("Turret target from position", String.format("%.1f", turretTarget), Logger.LogLevels.DEBUG);
        logger.log("Table RPM / hood / pitch reduction", String.format("%.0f / %.3f / %.5f", targetRPM, hoodTarget, pitchReductionFactor), Logger.LogLevels.DEBUG);
    }
}
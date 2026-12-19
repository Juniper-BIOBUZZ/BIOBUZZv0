package org.firstinspires.ftc.teamcode.Core;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Config
public class Pinpoint {

    public RobotSettings robotSettings;

    GoBildaPinpointDriver odo;
    Pose2D pos;

    private final PinpointLocalizer pedro;

    private boolean lastUpdateValid = false;
    private String readIssue = null;

    private Pose2D pendingPose = null;
    private boolean poseSent = false;
    private int loopsSinceSent = 0;
    private final ElapsedTime goodFor = new ElapsedTime();
    private boolean readingGood = false;
    private int timesSent = 0;
    private final ElapsedTime sinceInit = new ElapsedTime();

    public static double VERIFY_TIME = 0.5;
    public static double RESET_SETTLE_TIME = 0.5;

    public static double JUMP_DISTANCE = 12;
    public static double JUMP_HEADING = 90;

    private int skipJumpCheck = 0;
    private boolean hasReading = false;
    private int jumpCount = 0;
    private String lastJump = "none";
    private int badReads = 0;

    public double x;
    public double y;
    public double heading;

    public static double Xoffset = -147.088;
    public static double YOffset = 38.9;

    // Original localization for existing test OpModes.
    public Pinpoint(MechanumHardwareMap mechanumHardwareMap) {
        pedro = null;

        odo = mechanumHardwareMap.getOdo();

        odo.setOffsets(Xoffset, YOffset, DistanceUnit.MM);

        odo.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        odo.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED
        );

        robotSettings = RobotSettings.load();

        odo.resetPosAndIMU();
        sinceInit.reset();
    }

    // Pedro localization for MainTeleOp.
    public Pinpoint(
            MechanumHardwareMap mechanumHardwareMap,
            HardwareMap hardwareMap
    ) {
        odo = mechanumHardwareMap.getOdo();
        robotSettings = RobotSettings.load();

        PinpointConfig config = new PinpointConfig(c -> {
            c.name.set("odo");

            c.offsetUnits.set(DistanceUnit.MM);
            c.globalDistanceUnit.set(DistanceUnit.INCH);

            c.xPodOffset.set(Xoffset);
            c.yPodOffset.set(YOffset);

            c.xPodDirection.set(
                    GoBildaPinpointDriver.EncoderDirection.FORWARD
            );

            c.yPodDirection.set(
                    GoBildaPinpointDriver.EncoderDirection.REVERSED
            );

            c.podType.set(
                    GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
            );

            c.resetMode.set(
                    PinpointLocalizer.ResetMode.RESET_AND_RECALIBRATE_IMU
            );
        });

        pedro = new PinpointLocalizer(hardwareMap, config);

        sinceInit.reset();
    }

    public void update() {
        lastUpdateValid = false;
        readIssue = null;

        try {
            updatePose();
        } catch (RuntimeException e) {
            badReads++;
            readIssue = "READ_FAILED";
        }
    }

    private void updatePose() {

        if (pendingPose != null
                && !poseSent
                && sinceInit.seconds() > RESET_SETTLE_TIME
                && odo.getDeviceStatus()
                == GoBildaPinpointDriver.DeviceStatus.READY) {

            if (pedro != null) {

                pedro.setPose(new Pose(
                        pendingPose.getX(DistanceUnit.INCH),
                        pendingPose.getY(DistanceUnit.INCH),
                        pendingPose.getHeading(AngleUnit.RADIANS)
                ));

            } else {
                odo.setPosition(pendingPose);
            }

            poseSent = true;
            loopsSinceSent = 0;
            readingGood = false;
            timesSent++;
        }

        if (pedro != null) {
            pedro.update();
        } else {
            odo.update();
        }

        GoBildaPinpointDriver.DeviceStatus status =
                odo.getDeviceStatus();

        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {

            if (status ==
                    GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) {
                badReads++;
            }

            return;
        }

        Pose2D nextPose;

        if (pedro != null) {

            Pose pose = pedro.pose();

            if (pose == null) {
                readIssue = "NO_POSE";
                return;
            }

            nextPose = new Pose2D(
                    DistanceUnit.INCH,
                    pose.x(),
                    pose.y(),
                    AngleUnit.RADIANS,
                    pose.heading()
            );

        } else {
            nextPose = odo.getPosition();
        }

        double newX = nextPose.getX(DistanceUnit.INCH);
        double newY = nextPose.getY(DistanceUnit.INCH);

        double newHeading =
                nextPose.getHeading(AngleUnit.DEGREES);

        if (!Double.isFinite(newX)
                || !Double.isFinite(newY)
                || !Double.isFinite(newHeading)) {

            readIssue = "NON_FINITE_POSE";
            return;
        }

        pos = nextPose;

        if (pendingPose != null && poseSent) {

            loopsSinceSent++;

            boolean matches = Math.hypot(
                    newX - pendingPose.getX(DistanceUnit.INCH),
                    newY - pendingPose.getY(DistanceUnit.INCH)
            ) < 1

                    && Math.abs(AngleUnit.normalizeDegrees(
                    newHeading -
                            pendingPose.getHeading(AngleUnit.DEGREES)
            )) < 2

                    && odo.getDeviceStatus()
                    == GoBildaPinpointDriver.DeviceStatus.READY;

            if (matches) {

                if (!readingGood) {
                    goodFor.reset();
                }

                readingGood = true;

                if (goodFor.seconds() >= VERIFY_TIME) {
                    pendingPose = null;
                    skipJumpCheck = 1;
                }

            } else {

                readingGood = false;

                if (loopsSinceSent > 3) {
                    poseSent = false;
                }
            }
        }

        // Jump diagnostics only. Does not reject a pose.
        if (pendingPose == null && skipJumpCheck > 0) {

            skipJumpCheck--;

        } else if (pendingPose == null && hasReading) {

            double moved = Math.hypot(newX - x, newY - y);

            double turned = Math.abs(
                    AngleUnit.normalizeDegrees(newHeading - heading)
            );

            if (moved > JUMP_DISTANCE || turned > JUMP_HEADING) {

                jumpCount++;

                lastJump = String.format(
                        "%.1f, %.1f, %.0f -&gt; %.1f, %.1f, %.0f at %.1f s after init, status %s",
                        x,
                        y,
                        heading,
                        newX,
                        newY,
                        newHeading,
                        sinceInit.seconds(),
                        odo.getDeviceStatus()
                );
            }
        }

        x = newX;
        y = newY;
        heading = newHeading;

        hasReading = true;
        lastUpdateValid = true;
    }

    public boolean isPoseValid() {
        return lastUpdateValid
                && positionSet()
                && odo.getDeviceStatus()
                == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    public String getStatus() {
        return readIssue != null
                ? readIssue
                : odo.getDeviceStatus().toString();
    }

    public int getTimesSent() {
        return timesSent;
    }

    public int getBadReads() {
        return badReads;
    }

    public int getJumpCount() {
        return jumpCount;
    }

    public String getLastJump() {
        return lastJump;
    }

    public double getHeading() {
        return heading;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public Pose2D getPos() {
        return pos;
    }

    public void setPosition(Pose2D pose) {
        lastUpdateValid = false;
        pendingPose = pose;
        poseSent = false;
        readingGood = false;
    }

    public boolean positionSet() {
        return pendingPose == null;
    }

    public void resetIMU() {

        Pose2D resetPose = new Pose2D(
                DistanceUnit.INCH,
                141.5,
                0,
                AngleUnit.DEGREES,
                0
        );

        if (pedro != null) {
            setPosition(resetPose);
        } else {
            odo.setPosition(resetPose);
        }
    }
}
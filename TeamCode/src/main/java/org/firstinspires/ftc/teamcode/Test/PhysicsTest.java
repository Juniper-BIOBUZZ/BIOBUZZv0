package org.firstinspires.ftc.teamcode.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;
import org.firstinspires.ftc.teamcode.Core.MechanumHardwareMap;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Core.Physics;
import org.firstinspires.ftc.teamcode.Core.Pinpoint;
import org.firstinspires.ftc.teamcode.Core.RobotSettings;
import org.firstinspires.ftc.teamcode.Launcher.FlywheelFSM;
import org.firstinspires.ftc.teamcode.Launcher.PositionFSM;
import org.firstinspires.ftc.teamcode.Launcher.TurretFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;

@Config
@TeleOp(name = "PhysicsTest", group = "Launcher")
public class PhysicsTest extends LinearOpMode {

    public static boolean ENABLE_FLYWHEEL = false;
    public static boolean ENABLE_INTAKE = false;
    public static boolean ENABLE_TRANSFER = false;
    public static boolean USE_PHYSICS = false;
    public static double ENTRY_ANGLE_DEG = 15.0;
    public static double SIDE_ENTRY_ANGLE_DEG = -10.5;
    public static double STRAIGHT_ZONE_HALF_WIDTH_IN = 12.0;
    public static double SIDE_BLEND_END_IN = 24.0;
    public static double RPM_TRIM_START_IN = 50.0;
    public static double RPM_TRIM_FULL_IN = 60.0;
    public static double FAR_RPM_SCALE = 0.96;

    public static double MANUAL_RPM = 1550;
    public static double MANUAL_HOOD = 0.0;

    private static final double GOAL_HEIGHT_IN = 1426.00983 / 25.4;
    private static final double MAX_RPM = 4000;
    private static final double TRANSFER_RPM = 700;
    private static final double GATE_OPEN_POS = 0.20;

    @Override
    public void runOpMode() throws InterruptedException {
        ENABLE_FLYWHEEL = false;
        ENABLE_INTAKE = false;
        ENABLE_TRANSFER = false;
        USE_PHYSICS = false;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);
        Logger logger = new Logger(telemetry);
        HWMap hwMap = new HWMap(hardwareMap);
        NewIntakeTransferHWmap feedMap = new NewIntakeTransferHWmap(hardwareMap);
        MechanumHardwareMap driveMap = new MechanumHardwareMap(hardwareMap);
        RobotSettings settings = RobotSettings.load();
        Pinpoint pinpoint = new Pinpoint(driveMap);
        pinpoint.setPosition(settings.startPosState.getPose2D());
        PositionFSM positionFSM = new PositionFSM(pinpoint, settings, logger);
        FlywheelFSM flywheel = new FlywheelFSM(hwMap, logger);
        TurretFSM turret = new TurretFSM(hwMap, logger);
        MotorWrapper transfer = new MotorWrapper(feedMap.getTransferMotor(), true, 1, false);

        feedMap.getIntakeMotor().motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feedMap.getIntakeMotor().motor.setDirection(DcMotorSimple.Direction.REVERSE);
        feedMap.getIntakeMotor().stopMotor();
        feedMap.getTransferMotor().stopMotor();
        feedMap.getTransferServo().setPosition(GateFSM.positionDown);
        flywheel.setTargetRPM(0);

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        double lastManualHood = MANUAL_HOOD;
        boolean lastUsePhysics = USE_PHYSICS;

        try {
            while (opModeIsActive()) {
                positionFSM.updateState();
                boolean trackingValid = positionFSM.isTrackingValid();
                if (trackingValid) {
                    turret.setTargetAngle(positionFSM.getTurretTarget());
                }
                turret.updateState(trackingValid);

                double distanceIn = trackingValid
                        ? positionFSM.getDistance() : Double.NaN;

                Physics.Shot autoShot = null;
                boolean autoHoodValid = false;
                double rpm = USE_PHYSICS ? Double.NaN : MANUAL_RPM;
                String entryStatus = USE_PHYSICS ? "NO TRACKING" : "MANUAL";
                double sideOffsetIn = Double.NaN;
                double approachAngleDeg = Double.NaN;
                double rpmScale = 1.0;

                if (USE_PHYSICS && trackingValid) {
                    Pose2D goal = settings.alliance.getCell(positionFSM.getCell());
                    double heading = Math.toRadians(pinpoint.getHeading());
                    double shooterX = pinpoint.getX()
                            + PositionFSM.TURRET_X * Math.cos(heading)
                            - PositionFSM.TURRET_Y * Math.sin(heading);
                    double faceDistanceIn = Math.abs(goal.getX(DistanceUnit.INCH) - shooterX);
                    double sideDistanceIn = Math.abs(goal.getY(DistanceUnit.INCH)
                            - (pinpoint.getY()
                            + PositionFSM.TURRET_X * Math.sin(heading)
                            + PositionFSM.TURRET_Y * Math.cos(heading)));
                    sideOffsetIn = sideDistanceIn;
                    approachAngleDeg = Math.toDegrees(
                            Math.atan2(sideDistanceIn, faceDistanceIn));

                    double startSideIn = Math.max(0.0, STRAIGHT_ZONE_HALF_WIDTH_IN);
                    double endSideIn = Math.max(startSideIn + 0.001, SIDE_BLEND_END_IN);
                    double blend = smoothStep((sideDistanceIn - startSideIn)
                            / (endSideIn - startSideIn));
                    double entryAngleDeg = ENTRY_ANGLE_DEG
                            + (SIDE_ENTRY_ANGLE_DEG - ENTRY_ANGLE_DEG) * blend;
                    String entryMode = sideDistanceIn <= startSideIn ? "STRAIGHT"
                            : sideDistanceIn >= endSideIn ? "SIDE" : "BLEND";
                    entryStatus = String.format("%s: %.1f deg", entryMode, entryAngleDeg);

                    autoShot = Physics.solveForLauncher(
                            distanceIn, faceDistanceIn, GOAL_HEIGHT_IN, entryAngleDeg);
                    autoHoodValid = autoShot.valid && Double.isFinite(autoShot.hoodServo)
                            && autoShot.hoodServo >= 0 && autoShot.hoodServo <= 1;
                    if (!autoHoodValid) {
                        entryStatus += " (NO AUTO HOOD)";
                    }

                    Physics.Shot shot = autoHoodValid ? autoShot : Physics.solveAtLaunchAngle(
                            distanceIn, Physics.exitHeightForServo(MANUAL_HOOD), GOAL_HEIGHT_IN,
                            Physics.launchAngleForServo(MANUAL_HOOD));
                    double calculatedRpm = Physics.estimatedFlywheelRpm(shot.ballSpeedInPerSec);
                    if (shot.valid && Double.isFinite(calculatedRpm)) {
                        double trimStart = Math.max(0.0, RPM_TRIM_START_IN);
                        double trimEnd = Math.max(trimStart + 0.001, RPM_TRIM_FULL_IN);
                        double farScale = Math.max(0.0, Math.min(1.0, FAR_RPM_SCALE));
                        rpmScale = 1.0 + (farScale - 1.0) * smoothStep(
                                (distanceIn - trimStart) / (trimEnd - trimStart));
                        calculatedRpm *= rpmScale;
                        if (calculatedRpm > 0 && calculatedRpm <= MAX_RPM) {
                            rpm = calculatedRpm;
                        }
                    }
                }

                double targetRpm = ENABLE_FLYWHEEL && Double.isFinite(rpm)
                        && rpm > 0 && rpm <= MAX_RPM ? rpm : 0;
                flywheel.setTargetRPM(targetRpm);
                flywheel.updateState();
                double actualRpm = flywheel.getCurrentRPM();

                boolean manualHoodValid = Double.isFinite(MANUAL_HOOD)
                        && MANUAL_HOOD >= 0 && MANUAL_HOOD <= 1;
                if (USE_PHYSICS) {
                    if (autoHoodValid) {
                        hwMap.getPitchServo().setPosition(autoShot.hoodServo);
                    }
                } else if (manualHoodValid
                        && (lastUsePhysics || Double.compare(MANUAL_HOOD, lastManualHood) != 0)) {
                    hwMap.getPitchServo().setPosition(MANUAL_HOOD);
                }
                lastManualHood = MANUAL_HOOD;
                lastUsePhysics = USE_PHYSICS;

                feedMap.getIntakeMotor().motor.setPower(ENABLE_INTAKE ? 1.0 : 0.0);
                if (ENABLE_TRANSFER) {
                    transfer.readVelocity();
                    transfer.setRPM(TRANSFER_RPM);
                } else {
                    feedMap.getTransferMotor().stopMotor();
                }

                feedMap.getTransferServo().setPosition(
                        gamepad1.right_trigger > 0.5 ? GATE_OPEN_POS : GateFSM.positionDown);

                if (USE_PHYSICS && !trackingValid) {
                    entryStatus = "NO TRACKING";
                }

                telemetry.addData("Dist (in)", distanceIn);
                telemetry.addData("Hood Cmd", hwMap.getPitchServo().getPosition());
                telemetry.addData("Target RPM", targetRpm);
                telemetry.addData("Actual RPM", actualRpm);
                telemetry.addData("Entry Mode / Target", entryStatus);
                telemetry.addData("Side Offset (in)", sideOffsetIn);
                telemetry.addData("Approach Angle (deg)", approachAngleDeg);
                telemetry.addData("RPM Scale", rpmScale);
                telemetry.addData("Flywheel Mode", flywheel.getControlMode());
                telemetry.addData("Flywheel Power", flywheel.getMotorPower());
                telemetry.addData("RPM Error", flywheel.getRPMError());
                telemetry.addData("At Speed", flywheel.AT_SPEED());
                telemetry.addData("Flywheel Fault", flywheel.getFault());
                telemetry.update();
                idle();
            }
        } finally {
            ENABLE_FLYWHEEL = false;
            ENABLE_INTAKE = false;
            ENABLE_TRANSFER = false;
            flywheel.setTargetRPM(0);
            hwMap.getFlywheelMotor().stopMotor();
            hwMap.getTurretMotor().stopMotor();
            feedMap.getIntakeMotor().stopMotor();
            feedMap.getTransferMotor().stopMotor();
            feedMap.getTransferServo().setPosition(GateFSM.positionDown);
        }
    }
    private static double smoothStep(double value) {
        double t = Math.max(0.0, Math.min(1.0, value));
        return t * t * (3.0 - 2.0 * t);
    }
}

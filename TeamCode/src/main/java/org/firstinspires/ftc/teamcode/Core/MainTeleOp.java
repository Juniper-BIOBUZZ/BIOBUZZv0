
package org.firstinspires.ftc.teamcode.Core;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Intake.IntakeFSM;
import org.firstinspires.ftc.teamcode.Launcher.LauncherFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM;

@TeleOp(group = "Launcher", name = "MainTeleOp")
public class MainTeleOp extends LinearOpMode {

    private static final double BELT_TARGET_RPM = 700;

    public static double GATE_PULSE_UP_POSITION = 0.20;
    public static double GATE_PULSE_MS = 350;

    @Override
    public void runOpMode() throws InterruptedException {
        Logger logger = new Logger(telemetry);
        HWMap hwMap = new HWMap(hardwareMap);
        MechanumHardwareMap driveMap = new MechanumHardwareMap(hardwareMap);
        NewIntakeTransferHWmap intakeTransferMap =
                new NewIntakeTransferHWmap(hardwareMap);

        RobotSettings settings = RobotSettings.load();

        RobotSettings.StartPos selectedStart = settings.startPosState;
        Pose2D start = selectedStart.getPose2D();

        Pinpoint pinpoint = new Pinpoint(driveMap);
        pinpoint.setPosition(start);

        TransferMotorFSM.targetVelocity = 0;
        GateFSM.targetPosition = GateFSM.positionDown;

        TransferFSM transferFSM = new TransferFSM(
                intakeTransferMap,
                telemetry
        );

        IntakeFSM intakeFSM = new IntakeFSM(
                intakeTransferMap,
                telemetry,
                transferFSM
        );

        double allianceForward = -90;

        final double[] fieldHeading = {
                start.getHeading(AngleUnit.DEGREES)
        };

        double headingOffset = 0;

        boolean manual = false;
        boolean beltEnabled = true;

        double manualRPM = 1500;
        double manualHood = 0.5;

        boolean lastCross = false;
        boolean lastSquare = false;
        boolean lastTriangle = false;
        boolean lastCircle = false;
        boolean lastL1 = false;
        boolean lastR1 = false;
        boolean lastDpadRight = false;
        boolean lastDpadLeft = false;
        boolean lastDpadUp = false;
        boolean lastCreate = false;
        boolean lastOptions = false;
        boolean lastL2 = false;

        ElapsedTime gatePulseTimer = new ElapsedTime();
        double gatePulseEndMs = -1;

        while (opModeInInit()) {
            if (settings.updateSelection(gamepad1)) {
                selectedStart = settings.startPosState;
                start = selectedStart.getPose2D();

                pinpoint.setPosition(start);
                fieldHeading[0] = start.getHeading(AngleUnit.DEGREES);
            }

            pinpoint.update();

            logger.log(
                    "<b><font color='orange'>Turret at zero; hood fully down BEFORE START</font></b>",
                    "",
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Alliance controls",
                    "Circle: RED; Cross: BLUE",
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Starting side controls",
                    "D-pad Up: NEAR; Down: FAR",
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Alliance",
                    settings.alliance,
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Starting side",
                    settings.startPosState.getSide(),
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Starting position",
                    selectedStart,
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Start pose set",
                    pinpoint.positionSet(),
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Pinpoint status",
                    pinpoint.getStatus(),
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Expected X / Y / heading",
                    String.format(
                            "%.1f / %.1f / %.1f",
                            start.getX(DistanceUnit.INCH),
                            start.getY(DistanceUnit.INCH),
                            start.getHeading(AngleUnit.DEGREES)
                    ),
                    Logger.LogLevels.PRODUCTION
            );

            logger.log(
                    "Pinpoint X / Y / heading",
                    String.format(
                            "%.1f / %.1f / %.1f",
                            pinpoint.getX(),
                            pinpoint.getY(),
                            pinpoint.getHeading()
                    ),
                    Logger.LogLevels.PRODUCTION
            );

            logger.print();
            idle();
        }

        if (isStopRequested()) {
            return;
        }

        LauncherFSM launcher = new LauncherFSM(
                hwMap,
                pinpoint,
                settings,
                logger
        );

        launcher.setEnabled(true);

        Drivetrain drivetrain = new Drivetrain(
                telemetry,
                gamepad1,
                driveMap,
                () -> fieldHeading[0],
                settings.alliance
        );

        drivetrain.setFieldCentric(true);

        lastCross = gamepad1.a;
        lastCircle = gamepad1.b;
        lastDpadUp = gamepad1.dpad_up;

        try {
            while (opModeIsActive()) {
                boolean cross = gamepad1.a;
                boolean square = gamepad1.x;
                boolean triangle = gamepad1.y;
                boolean circle = gamepad1.b;

                boolean l1 = gamepad1.left_bumper;
                boolean r1 = gamepad1.right_bumper;
                boolean l2 = gamepad1.left_trigger > 0.5;
                boolean r2 = gamepad1.right_trigger > 0.5;

                boolean dpadRight = gamepad1.dpad_right;
                boolean dpadLeft = gamepad1.dpad_left;
                boolean dpadUp = gamepad1.dpad_up;

                boolean create = gamepad1.back;
                boolean options = gamepad1.start;

                logger.updateLoggingLevel(create && !lastCreate);

                if (cross && !lastCross) {
                    launcher.toggleEnabled();
                }

                if (square && !lastSquare) {
                    launcher.switchCell();
                }

                if (triangle && !lastTriangle) {
                    manual = !manual;
                }

                if (l2 && !lastL2) {
                    intakeFSM.forceStop();
                    beltEnabled = false;
                }

                if (manual) {
                    if (dpadUp && !lastDpadUp) {
                        manualRPM += 25;
                    }
                } else {
                    if (dpadUp) {
                        drivetrain.setFieldCentric(true);
                    }

                    if (dpadRight && !lastDpadRight) {
                        beltEnabled = !beltEnabled;
                    }

                    if (dpadLeft && !lastDpadLeft) {
                        beltEnabled = false;
                    }
                }

                launcher.setManual(
                        manual,
                        manualRPM,
                        manualHood
                );

                launcher.updateState();

                if (r1 && !lastR1) {
                    launcher.shotStarted();

                    gatePulseEndMs = gatePulseTimer.milliseconds()
                            + Math.max(0, GATE_PULSE_MS);
                }

                intakeFSM.updateState(
                        circle && !lastCircle,
                        l1 && !lastL1
                );

                double flywheelTargetRPM =
                        launcher.flywheelFSM.getTargetRPM();

                double flywheelCurrentRPM =
                        launcher.flywheelFSM.getCurrentRPM();

                boolean flywheelReadyForTransfer =
                        flywheelTargetRPM > 0
                                && flywheelCurrentRPM
                                >= flywheelTargetRPM - 100;

                TransferMotorFSM.targetVelocity =
                        beltEnabled && flywheelReadyForTransfer
                                ? BELT_TARGET_RPM
                                : 0;

                transferFSM.updateState(false, false);

                boolean gatePulseActive =
                        gatePulseTimer.milliseconds() < gatePulseEndMs;

                double gateCommand = r2
                        ? GateFSM.positionUp
                        : gatePulseActive
                        ? GATE_PULSE_UP_POSITION
                        : GateFSM.positionDown;

                GateFSM.targetPosition = gateCommand;

                intakeTransferMap.getTransferServo()
                        .setPosition(gateCommand);

                boolean poseValid = pinpoint.positionSet()
                        && "READY".equals(pinpoint.getStatus())
                        && Double.isFinite(pinpoint.getHeading())
                        && Double.isFinite(pinpoint.getX())
                        && Double.isFinite(pinpoint.getY());

                if (poseValid) {
                    fieldHeading[0] = AngleUnit.normalizeDegrees(
                            pinpoint.getHeading() + headingOffset
                    );

                    if (options && !lastOptions) {
                        headingOffset = AngleUnit.normalizeDegrees(
                                allianceForward - pinpoint.getHeading()
                        );

                        fieldHeading[0] = allianceForward;
                    }
                }

                if (poseValid || !drivetrain.isFieldCentric()) {
                    drivetrain.update();
                } else {
                    driveMap.getFrontLeftMotor().setPower(0);
                    driveMap.getFrontRightMotor().setPower(0);
                    driveMap.getBackLeftMotor().setPower(0);
                    driveMap.getBackRightMotor().setPower(0);
                }

                logger.log(
                        "<font color='yellow'>----------INTAKE / TRANSFER----------</font>",
                        "",
                        Logger.LogLevels.PRODUCTION
                );

                logger.log(
                        "Intake controls",
                        "L1: stop/start; Circle: intake/eject",
                        Logger.LogLevels.PRODUCTION
                );

                logger.log(
                        "Combined stop",
                        "L2: stop intake + transfer",
                        Logger.LogLevels.PRODUCTION
                );

                String transferStatus;

                if (!beltEnabled) {
                    transferStatus = "STOPPED BY DRIVER";
                } else if (!flywheelReadyForTransfer) {
                    transferStatus = "PAUSED - FLYWHEEL BELOW TARGET";
                } else {
                    transferStatus = "RUNNING (" + BELT_TARGET_RPM + " RPM)";
                }

                logger.log(
                        "Transfer belt",
                        transferStatus,
                        Logger.LogLevels.PRODUCTION
                );

                logger.log(
                        "Gate (R2)",
                        r2
                                ? "HELD UP"
                                : gatePulseActive
                                ? "R1 PULSE"
                                : "DOWN",
                        Logger.LogLevels.PRODUCTION
                );

                logger.log(
                        "Pinpoint drive valid",
                        poseValid,
                        Logger.LogLevels.PRODUCTION
                );

                logger.log(
                        "FC field heading",
                        String.format("%.1f", fieldHeading[0]),
                        Logger.LogLevels.DEBUG
                );

                logger.log(
                        "Pinpoint X / Y / heading",
                        String.format(
                                "%.1f / %.1f / %.1f",
                                pinpoint.getX(),
                                pinpoint.getY(),
                                pinpoint.getHeading()
                        ),
                        Logger.LogLevels.DEBUG
                );

                logger.log(
                        "Flywheel enabled",
                        launcher.isEnabled(),
                        Logger.LogLevels.PRODUCTION
                );

                if (manual) {
                    logger.log(
                            "Manual RPM",
                            manualRPM,
                            Logger.LogLevels.PRODUCTION
                    );

                    logger.log(
                            "Manual hood",
                            manualHood,
                            Logger.LogLevels.PRODUCTION
                    );
                }

                launcher.log();
                logger.print();

                lastCross = cross;
                lastSquare = square;
                lastTriangle = triangle;
                lastCircle = circle;
                lastL1 = l1;
                lastR1 = r1;
                lastL2 = l2;
                lastDpadRight = dpadRight;
                lastDpadLeft = dpadLeft;
                lastDpadUp = dpadUp;
                lastCreate = create;
                lastOptions = options;
            }
        } finally {
            driveMap.getFrontLeftMotor().setPower(0);
            driveMap.getFrontRightMotor().setPower(0);
            driveMap.getBackLeftMotor().setPower(0);
            driveMap.getBackRightMotor().setPower(0);

            TransferMotorFSM.targetVelocity = 0;

            intakeTransferMap.getIntakeMotor().stopMotor();
            intakeTransferMap.getTransferMotor().stopMotor();

            hwMap.getFlywheelMotor().stopMotor();
            hwMap.getTurretMotor().stopMotor();
            hwMap.getPitchServo().setPosition(0);

            GateFSM.targetPosition = GateFSM.positionDown;

            intakeTransferMap.getTransferServo()
                    .setPosition(GateFSM.positionDown);
        }
    }
}

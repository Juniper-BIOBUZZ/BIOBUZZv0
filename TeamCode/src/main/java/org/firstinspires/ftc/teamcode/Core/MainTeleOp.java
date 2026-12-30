package org.firstinspires.ftc.teamcode.Core;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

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

    @Override
    public void runOpMode() throws InterruptedException {
        Logger logger = new Logger(telemetry);
        HWMap hwMap = new HWMap(hardwareMap);
        MechanumHardwareMap driveMap = new MechanumHardwareMap(hardwareMap);
        NewIntakeTransferHWmap intakeTransferMap = new NewIntakeTransferHWmap(hardwareMap);
        RobotSettings settings = RobotSettings.load();

        Pose2D start;
        if (MainAuto.endPose != null) {
            start = MainAuto.endPose;
            MainAuto.endPose = null;
        } else {
            start = RobotSettings.StartPos.forAlliance(settings.alliance).getPose2D();
        }

        Pinpoint pinpoint = new Pinpoint(driveMap);
        pinpoint.setPosition(start);

        LauncherFSM launcher = new LauncherFSM(hwMap, pinpoint, settings, logger);
        launcher.setEnabled(false);

        TransferMotorFSM.targetVelocity = 0;
        GateFSM.targetPosition = GateFSM.positionDown;

        TransferFSM transferFSM = new TransferFSM(intakeTransferMap, telemetry);
        IntakeFSM intakeFSM = new IntakeFSM(intakeTransferMap, telemetry, transferFSM);

        double allianceForward;
        if (settings.alliance == RobotSettings.Alliance.RED) {
            allianceForward = -90;
        } else {
            allianceForward = 90;
        }
        final double[] fieldHeading = {start.getHeading(AngleUnit.DEGREES)};
        double headingOffset = 0;

        Drivetrain drivetrain = new Drivetrain(
                telemetry,
                gamepad1,
                driveMap,
                () -> fieldHeading[0],
                settings.alliance
        );
        drivetrain.setFieldCentric(true);
        boolean manual = false;
        boolean beltEnabled = true;

        double manualRPM = 1500;
        double manualHood = 0.5;
        double manualTurret = 0;

        // GAMEPAD 1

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

        // GAMEPAD 2

        boolean secondLastDpadUp = false;
        boolean secondLastDpadRight = false;
        boolean secondLastDpadLeft = false;
        boolean secondLastDpadDown = false;
        boolean secondLastTriangle = false;
        boolean secondLastCreate = false;
        boolean secondLastOptions = false;
        boolean secondLastCross = false;

        while (opModeInInit()) {
            pinpoint.update();

            logger.log(
                    "<b><font color='orange'>Turret at zero; hood fully down BEFORE START</font></b>",
                    "",
                    Logger.LogLevels.PRODUCTION
            );
            logger.log("Alliance", settings.alliance, Logger.LogLevels.PRODUCTION);
            logger.log("Pose Source", MainAuto.endPose != null ? "<font color='green'>AUTO END POSE</font>" : "<font color='yellow'>DEFAULT WALL POSE</font>", Logger.LogLevels.PRODUCTION);
            logger.log("Start pose set", pinpoint.positionSet() ? "<font color='green'>YES</font>" : "<font color='red'>NO</font>", Logger.LogLevels.PRODUCTION);
            logger.log("Pinpoint status", "READY".equals(pinpoint.getStatus()) ? "<font color='green'>READY</font>" : "<font color='red'>" + pinpoint.getStatus() + "</font>", Logger.LogLevels.PRODUCTION);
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

        launcher.setEnabled(true);

        try {
            while (opModeIsActive()) {

                // GAMEPAD 1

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

                // GAMEPAD 2

                boolean secondCross = gamepad2.a;
                boolean secondTriangle = gamepad2.y;

                boolean secondDpadRight = gamepad2.dpad_right;
                boolean secondDpadLeft = gamepad2.dpad_left;
                boolean secondDpadUp = gamepad2.dpad_up;
                boolean secondDpadDown = gamepad2.dpad_down;

                boolean secondCreate = gamepad2.back;
                boolean secondOptions = gamepad2.start;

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

/*                if (secondDpadDown && !secondLastDpadDown) {
                    if (secondTriangle) {
                        beltEnabled = false;
                    } else {
                        beltEnabled = true;
                    }
                }*/

                if (create && !manual && !secondLastCreate) {
                    manual = true;
                } else if (create && manual && !secondLastCreate) {
                    manual = false;
                }


                if (secondDpadDown && !secondLastDpadDown) {
                    manualHood = Math.max(0.0, manualHood - 0.05);
                }

                if (secondDpadUp && !secondLastDpadUp) {
                    manualHood = Math.min(1.0, manualHood + 0.05);
                }

                if (secondCross && !secondLastCross) {
                    manualRPM = Math.max(0, manualRPM - 25);
                }

                if (secondTriangle && !secondLastTriangle) {
                    manualRPM += 25;
                }

                if (secondDpadRight && !secondLastDpadRight) {
                    manualTurret -= 5;
                }

                if (secondDpadLeft && !secondLastDpadLeft) {
                    manualTurret += 5;
                }

                RobotSettings.StartPos relocalPos = null;


                if (secondCreate && !secondLastCreate) {
                    relocalPos = RobotSettings.StartPos.RED_AUDIENCE_WALL_UPPER;

                } else if (secondOptions && !secondLastOptions) {
                    relocalPos = RobotSettings.StartPos.BLUE_BACK_WALL_UPPER;
                }

                if (relocalPos != null) {
                    Pose2D pose = relocalPos.getPose2D();
                    pinpoint.setPosition(pose);

                    double targetHeading = AngleUnit.normalizeDegrees(pose.getHeading(AngleUnit.DEGREES));
                    headingOffset = AngleUnit.normalizeDegrees(targetHeading - pose.getHeading(AngleUnit.DEGREES));
                    fieldHeading[0] = targetHeading;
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

                launcher.setManual(manual, manualRPM, manualHood, manualTurret);
                launcher.update();

                if (r1 && !lastR1) {
                    launcher.shotStarted();
                }

                intakeFSM.updateState(
                        circle && !lastCircle,
                        l1 && !lastL1
                );
                double flywheelTargetRPM = launcher.flywheelFSM.getTargetRPM();
                double flywheelCurrentRPM = launcher.flywheelFSM.getCurrentRPM();

                boolean flywheelReadyForTransfer =
                        flywheelTargetRPM > 0
                                && flywheelCurrentRPM >= flywheelTargetRPM - 100;

                TransferMotorFSM.targetVelocity =
                        beltEnabled && flywheelReadyForTransfer
                                ? BELT_TARGET_RPM
                                : 0;

                GateFSM.targetPosition = r2
                        ? GateFSM.positionUp
                        : GateFSM.positionDown;


                transferFSM.updateState(false, false);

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

                drivetrain.update();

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
                    transferStatus = "<font color='red'>STOPPED BY DRIVER</font>";
                } else if (!flywheelReadyForTransfer) {
                    transferStatus = "<font color='orange'>PAUSED - FLYWHEEL BELOW TARGET</font>";
                } else {
                    transferStatus = "<font color='green'>RUNNING (" + (int) BELT_TARGET_RPM + " RPM)</font>";
                }

                logger.log("Transfer belt", transferStatus, Logger.LogLevels.PRODUCTION);
                logger.log(
                        "Gate (R2)",
                        r2 ? "<font color='green'>UP</font>" : "DOWN",
                        Logger.LogLevels.PRODUCTION
                );
                logger.log("Pinpoint drive valid", poseValid ? "<font color='green'>YES</font>" : "<font color='red'>NO</font>", Logger.LogLevels.PRODUCTION);
                logger.log(
                        "FC field heading",
                        String.format("%.1f&deg;", fieldHeading[0]),
                        Logger.LogLevels.DEBUG
                );
                logger.log(
                        "Pinpoint X / Y / heading",
                        String.format(
                                "%.1f in / %.1f in / %.1f&deg;",
                                pinpoint.getX(),
                                pinpoint.getY(),
                                pinpoint.getHeading()
                        ),
                        Logger.LogLevels.DEBUG
                );
                logger.log("Flywheel enabled", launcher.isEnabled() ? "<font color='green'>YES</font>" : "<font color='red'>NO</font>", Logger.LogLevels.PRODUCTION);

                if (manual) {
                    logger.log("Manual RPM", String.format("%.0f", manualRPM), Logger.LogLevels.PRODUCTION);
                    logger.log("Manual hood", String.format("%.2f", manualHood), Logger.LogLevels.PRODUCTION);
                    logger.log("Manual turret", String.format("%.1f&deg;", manualTurret), Logger.LogLevels.PRODUCTION);
                }

                launcher.log();
                logger.print();

                // GAMEPAD 1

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

                // GAMEPAD 2

                secondLastDpadUp = secondDpadUp;
                secondLastDpadRight = secondDpadRight;
                secondLastDpadLeft = secondDpadLeft;
                secondLastDpadDown = secondDpadDown;
                secondLastTriangle = secondTriangle;
                secondLastCreate = secondCreate;
                secondLastOptions = secondOptions;
                secondLastCross = secondCross;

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
            intakeTransferMap.getTransferServo().setPosition(GateFSM.positionDown);
        }
    }
}
package org.firstinspires.ftc.teamcode.Core;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Intake.IntakeFSM;
import org.firstinspires.ftc.teamcode.Launcher.LauncherFSM;
import org.firstinspires.ftc.teamcode.Launcher.TurretFSM;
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

        Pose2D start = RobotSettings.StartPos.forAlliance(settings.alliance).getPose2D();

        Pinpoint pinpoint = new Pinpoint(driveMap);
        pinpoint.setPosition(start);

        LauncherFSM launcher = new LauncherFSM(hwMap, pinpoint, settings, logger);
        TurretFSM turretFSM = new TurretFSM(hwMap, logger);
        launcher.setEnabled(true);

        TransferMotorFSM.targetVelocity = 0;
        GateFSM.targetPosition = GateFSM.positionDown;

        TransferFSM transferFSM = new TransferFSM(intakeTransferMap, telemetry);
        IntakeFSM intakeFSM = new IntakeFSM(intakeTransferMap, telemetry, transferFSM);

        double allianceForward = -90;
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

        while (opModeInInit()) {
            pinpoint.update();

            logger.log(
                    "<b><font color='orange'>Turret at zero; hood fully down BEFORE START</font></b>",
                    "",
                    Logger.LogLevels.PRODUCTION
            );
            logger.log("Alliance", settings.alliance, Logger.LogLevels.PRODUCTION);
            logger.log("Start pose set", pinpoint.positionSet(), Logger.LogLevels.PRODUCTION);
            logger.log("Pinpoint status", pinpoint.getStatus(), Logger.LogLevels.PRODUCTION);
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
                boolean secondSquare = gamepad2.x;
                boolean secondTriangle = gamepad2.y;
                boolean secondCircle = gamepad2.b;

                boolean secondDpadRight = gamepad2.dpad_right;
                boolean secondDpadLeft = gamepad2.dpad_left;
                boolean secondDpadUp = gamepad2.dpad_up;
                boolean secondDpadDown = gamepad1.dpad_down;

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

                if (secondDpadDown && !secondLastDpadDown && beltEnabled) {
                    beltEnabled = false;
                }  else {
                    beltEnabled = true;
                }

                if (secondDpadUp && !secondLastDpadUp) {
                    manualRPM = manualRPM + 25;
                }

                if (secondDpadLeft && !secondLastDpadLeft) {
                    manualHood = manualHood + 0.1;
                }

                if (secondDpadRight && !secondLastDpadRight) {
                    manualTurret = manualTurret + 0.01;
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

                launcher.setManual(manual, manualRPM, manualHood);
                turretFSM.setTurretManual(manualTurret);
                launcher.updateState();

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

                logger.log("Transfer belt", transferStatus, Logger.LogLevels.PRODUCTION);
                logger.log(
                        "Gate (R2)",
                        r2 ? "UP" : "DOWN",
                        Logger.LogLevels.PRODUCTION
                );
                logger.log("Pinpoint drive valid", poseValid, Logger.LogLevels.PRODUCTION);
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
                logger.log("Flywheel enabled", launcher.isEnabled(), Logger.LogLevels.PRODUCTION);

                if (manual) {
                    logger.log("Manual RPM", manualRPM, Logger.LogLevels.PRODUCTION);
                    logger.log("Manual hood", manualHood, Logger.LogLevels.PRODUCTION);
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

package org.firstinspires.ftc.teamcode.Launcher.testClasses;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import org.firstinspires.ftc.teamcode.Core.Drivetrain;
import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.MechanumHardwareMap;
import org.firstinspires.ftc.teamcode.Core.Pinpoint;
import org.firstinspires.ftc.teamcode.Core.RobotSettings;
import org.firstinspires.ftc.teamcode.Launcher.LauncherFSM;

@TeleOp(name = "LauncherFSMTest", group = "Launcher")
public class LauncherFSMTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        Logger logger = new Logger(telemetry);

        HWMap hwMap = new HWMap(hardwareMap);
        MechanumHardwareMap driveMap = new MechanumHardwareMap(hardwareMap);
        RobotSettings settings = RobotSettings.load();

        Pose2D start = settings.startPosState.getPose2D();

        Pinpoint pinpoint = new Pinpoint(driveMap, hardwareMap);
        pinpoint.setPosition(start);

        LauncherFSM launcher = new LauncherFSM(hwMap, pinpoint, settings, logger);
        launcher.setEnabled(false);

        double allianceForward = settings.alliance == RobotSettings.Alliance.BLUE ? -90 : 90;

        final double[] fieldHeading = {start.getHeading(AngleUnit.DEGREES)};

        double headingOffset = 0;

        Drivetrain drivetrain = new Drivetrain(telemetry, gamepad1, driveMap, () -> fieldHeading[0], settings.alliance);

        drivetrain.setFieldCentric(true);

        boolean lastOptions = false;
        boolean lastCreate = false;

        try {

            while (opModeInInit()) {

                pinpoint.update();

                logger.log("<b><font color='orange'>Turret at zero; hood fully down BEFORE START</font></b>", "", Logger.LogLevels.PRODUCTION);
                logger.log("Alliance", settings.alliance, Logger.LogLevels.PRODUCTION);
                logger.log("Start pose set", pinpoint.positionSet() ? "YES" : "NO", Logger.LogLevels.PRODUCTION);
                logger.log("Pinpoint status", pinpoint.getStatus(), Logger.LogLevels.PRODUCTION);
                logger.log("Expected X / Y / heading", String.format("%.1f / %.1f / %.1f", start.getX(DistanceUnit.INCH), start.getY(DistanceUnit.INCH), start.getHeading(AngleUnit.DEGREES)), Logger.LogLevels.PRODUCTION);
                logger.log("Pinpoint X / Y / heading", String.format("%.1f / %.1f / %.1f", pinpoint.getX(), pinpoint.getY(), pinpoint.getHeading()), Logger.LogLevels.PRODUCTION);

                logger.print();
                idle();
            }

            if (isStopRequested()) return;

            while (opModeIsActive()) {

                boolean options = gamepad1.start;
                boolean create = gamepad1.back;

                logger.updateLoggingLevel(create && !lastCreate);
                launcher.updateState();
                if (pinpoint.isPoseValid()) {
                    fieldHeading[0] = AngleUnit.normalizeDegrees(pinpoint.getHeading() + headingOffset);
                    if (options && !lastOptions) {
                        headingOffset = AngleUnit.normalizeDegrees(allianceForward - pinpoint.getHeading());
                        fieldHeading[0] = allianceForward;
                    }
                }

                drivetrain.update();

                launcher.log();
                logger.print();

                lastOptions = options;
                lastCreate = create;

                idle();
            }

        } finally {
            launcher.setEnabled(false);
            driveMap.getFrontLeftMotor().setPower(0);
            driveMap.getFrontRightMotor().setPower(0);
            driveMap.getBackLeftMotor().setPower(0);
            driveMap.getBackRightMotor().setPower(0);
            hwMap.getFlywheelMotor().stopMotor();
            hwMap.getTurretMotor().stopMotor();
            hwMap.getPitchServo().setPosition(1.0);
        }
    }
}

package org.firstinspires.ftc.teamcode.Core;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "Robot Settings", group = "A")
public class ConfigOpMode extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        RobotSettings settings = RobotSettings.load();

        telemetry.addLine("Press START to configure robot settings");
        telemetry.addData("Alliance", settings.alliance);
        telemetry.addData("Starting side", settings.startPosState.getSide());
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            settings.updateSelection(gamepad1);

            Pose2D start = settings.startPosState.getPose2D();

            telemetry.addData(
                    "Alliance controls",
                    "Circle: RED | Cross: BLUE"
            );

            telemetry.addData(
                    "Side controls",
                    "D-pad Up: HIVE SIDE | Down: FLOWER SIDE"
            );

            telemetry.addData(
                    "Location controls",
                    "Y: UPPER | X: LOWER"
            );

            telemetry.addData(
                    "Selected alliance",
                    settings.alliance
            );

            telemetry.addData(
                    "Selected side",
                    settings.startPosState.getSide()
            );

            telemetry.addData(
                    "Selected location",
                    settings.location
            );

            telemetry.addData(
                    "Starting position",
                    settings.startPosState
            );

            telemetry.addData(
                    "Start X / Y / Heading",
                    String.format(
                            "%.1f / %.1f / %.1f",
                            start.getX(DistanceUnit.INCH),
                            start.getY(DistanceUnit.INCH),
                            start.getHeading(AngleUnit.DEGREES)
                    )
            );

            telemetry.addData(
                    "Starting cell",
                    settings.alliance.startUpCell()
            );

            telemetry.addLine("Press STOP to finish");
            telemetry.update();

            idle();
        }

        settings.save();
    }
}

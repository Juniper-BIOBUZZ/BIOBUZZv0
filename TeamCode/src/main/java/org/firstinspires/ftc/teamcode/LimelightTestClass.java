package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

@TeleOp
public class LimelightTestClass extends LinearOpMode {

    private Limelight3A limelight3A;
    private LimelightWrapper limelightWrapper;


    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");

        limelightWrapper = new LimelightWrapper(limelight3A, telemetry);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            limelightWrapper.update();

            if (limelightWrapper.hasTarget()) {
                telemetry.addData("CURRENT ID", limelightWrapper.getcurrentID());
                telemetry.addData("Target Status", "Target Found (ID: %d)", limelightWrapper.getcurrentID());

                telemetry.addData("Flat Line Distance", limelightWrapper.getFlatDistance());

                //limelight pos
                telemetry.addData("CAM X-relative to TGT.", limelightWrapper.getX());
                telemetry.addData("CAM Z-relative to TGT.", limelightWrapper.getZ());
                telemetry.addData("CAM Y-relative to TGT.", limelightWrapper.getY());
                //april tag
                telemetry.addData("Real April Tag Heigt", limelightWrapper.getHeight());
            } else {
                telemetry.addData("Target Status", "No Target Detected");
            }

            telemetry.update();
        }
    }
}
//
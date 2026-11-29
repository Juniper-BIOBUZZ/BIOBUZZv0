package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class LLHighLow extends LinearOpMode {

    private Limelight3A limelight3A;
    private LimelightWrapper limelightWrapper;

    @Override
    public void runOpMode(){
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");

        limelightWrapper = new LimelightWrapper(limelight3A, telemetry);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            limelightWrapper.update();
            //Around 1280 mm height
            //all these calcs in M
            double x = 1.28-limelightWrapper.getY();
            //tolerance of 0.15 M
            boolean highRange = ((x >= -0.15) && (x <= 0.15));

            if (limelightWrapper.hasTarget()) {

                if (highRange){
                    telemetry.addData("Up or Down?", "Up");
                } else{
                    telemetry.addData("Up or Down?", "Down");
                }


                telemetry.addData("Target Status", "Target Found (ID: %d)", limelightWrapper.getcurrentID());
                telemetry.addData("Correct Target?",limelightWrapper.correctID());

                //limelight pos
                telemetry.addData("Robot X-relative to CAM.", "%.2f meters", limelightWrapper.getX());
                telemetry.addData("Robot Z-relative to CAM.", "%.2f meters", limelightWrapper.getZ());
                telemetry.addData("Robot Y-relative to CAM.", "%.2f meters", limelightWrapper.getY());
            } else {
                telemetry.addData("Target Status", "No Target Detected");
                telemetry.addData("Up or Down?", "Unable to detect w/o Target");
            }

            telemetry.update();
        }
    }
}
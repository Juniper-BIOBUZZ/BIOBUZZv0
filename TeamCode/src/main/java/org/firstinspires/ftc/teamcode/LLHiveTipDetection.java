package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class LLHiveTipDetection extends LinearOpMode {

    private Limelight3A limelight3A;
    private LimelightWrapper limelightWrapper;
    public static boolean blueMode = true;
    public static boolean redMode = true;
    boolean highRange = false;
    double x = 0;
    @Override
    public void runOpMode(){
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelightWrapper = new LimelightWrapper(limelight3A, telemetry);
        limelightWrapper.setPipeline(0);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            limelightWrapper.update();
            //Approximately 1280 mm height
            //all these calcs in meters
            double x = Math.abs(-1.28-limelightWrapper.getHeight());
            //gets difference
            //checks if in range for being untipped or not
            highRange = (x <= 0.31);

            if (gamepad1.cross){
                blueMode = true;
                redMode = false;
            }
            if (gamepad1.triangle){
                blueMode = false;
                redMode = true;
            }
            if (limelightWrapper.hasTarget()) {

                if (highRange){
                    telemetry.addData("HIVE TIPPED?", "NO");
                } else{
                    telemetry.addData("HIVE TIPPED?", "YES");
                }

                //id stuff
                telemetry.addData("CURRENT ID",limelightWrapper.getcurrentID());
                telemetry.addData("TARGET STATUS", "TARGET FOUND (ID: %d)", limelightWrapper.getcurrentID());

                //limelight pos
                telemetry.addData("CAM X(relative to TGT)", "%.2f meters", limelightWrapper.getX());
                telemetry.addData("CAM Z(relative to TGT)", "%.2f meters", limelightWrapper.getZ());
                telemetry.addData("CAM Y(relative to TGT)", "%.2f meters", limelightWrapper.getY());
                //hive tip stuff
                telemetry.addData("Real April Tag Height", limelightWrapper.getHeight());
                telemetry.addData("In Range", highRange);
            } else {
                telemetry.addData("TARGET STATUS", "NO TARGET DETECTED");
                telemetry.addData("HIVE TIPPED?", "NO TARGET DETECTED");
            }
            //alliance
            telemetry.addData("Blue Alliance?(cross)", blueMode);
            telemetry.addData("Red Alliance?(triangle)", redMode);
            telemetry.addData("Current Pipeline:", limelightWrapper.getCurrentPipeline());
            telemetry.update();
        }
    }
}
//
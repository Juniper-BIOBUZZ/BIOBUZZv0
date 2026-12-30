package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class LimelightPollenDetection extends LinearOpMode {

    private Limelight3A limelight3A;
    private LimelightWrapper limelightWrapper;
    private double xDegIntakeThreshold = 0; //update with truth post testing-shouk
    private double yDegIntakeThreshold = 0; //update with truth post testing
    /*
    for y-threshold it should be the number that if u go lower than(cuz negtaive numbers) then that
    means intake is at pollen-no tolerance rlly for this

    for x-threshold it should be just whatever the center of the robot is(if limelight is at center
    then it should be 0(w/TOLERANCE))
    */
    private double XdegTolerance = 5;
    private double currentXDeg = 0;
    private double currentYDeg = 0;


    @Override
    public void runOpMode(){
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelightWrapper = new LimelightWrapper(limelight3A, telemetry);
        limelightWrapper.setPipeline(1);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            limelightWrapper.update();
            currentXDeg = limelightWrapper.getPollenTx();
            currentYDeg = limelightWrapper.getPollenTy();
            if (limelightWrapper.hasPollen()) {
                //degrees, limelight cam is the origin, 2D
                telemetry.addData("TARGET STATUS", "TARGET DETECTED");

                //y for more how much to move forward/backward and x for how much to turn left and right
                //remember something like tx=30 degrees means the pollen is 30 degree right, not the cam is tiled or something

                if ((currentYDeg < yDegIntakeThreshold) && (Math.abs(currentXDeg-xDegIntakeThreshold)< XdegTolerance)){
                    telemetry.addData("Robot At Target + Ready to Intake?", "Yes");
                } else {
                    telemetry.addData("Robot At Target + Ready to Intake?", "NO");
                }
                telemetry.addData("CAM-LENS to CLOSEST Pollen X Angle:", currentXDeg);
                telemetry.addData("CAM-LENS to CLOSEST Pollen Y Angle:", currentYDeg);

            } else {
                telemetry.addData("TARGET STATUS", "NO TARGET DETECTED");
            }
            telemetry.addData("Current Pipeline:", limelightWrapper.getCurrentPipeline());
            telemetry.update();
        }
    }
}
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

public class LimelightWrapper {

    private Limelight3A limelight;

    private boolean hasValidTarget = false;
    private double x_m = 0;
    private double y_m = 0;
    private double z_m = 0;
    private double fieldX = 0;
    private double fieldY = 0;
    private int currentID = 0;
    private double flatDistance_m;
    private Telemetry telemetry;
    private double AprilTagHeight;
    private int[]  BLUE_TARGET_ID = {38,39,40,41,42,43,44,45};
    private int[] RED_TARGET_ID = {30,31,32,33,34,35,36,37};

    /*
    private final double GOAL_X_METERS = 12.6; //in inches-unconverted
    private final double GOAL_Y_METERS = 12.75; //in inches-unconverted
*/ //not sure about these
    public LimelightWrapper(Limelight3A limelight3A, Telemetry telemetry) {
        limelight = limelight3A;
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(0);
        this.telemetry = telemetry;
    }

    public void update() {
        LLResult result = limelight.getLatestResult();
        telemetry.addData("is there a limelight result", !(result == null));
        telemetry.addData("is there a valid limelight result", result.isValid());

        if (result == null) {
            hasValidTarget = false;
            return;
        }

        if (!result.isValid()) {
            hasValidTarget = false;
            return;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        //gets all reading data from camera,

        if (fiducials == null || fiducials.isEmpty()) {
            hasValidTarget = false;
            return;
        }


        LLResultTypes.FiducialResult fiducial = null;
        for (LLResultTypes.FiducialResult f : fiducials) {
            if (LLHiveTipDetection.blueMode) {
                if (isBlueTargetId(f.getFiducialId())) {
                    fiducial = f;
                    break;
                }
            }
            if (LLHiveTipDetection.redMode) {
                if (isRedTargetId(f.getFiducialId())) {
                    fiducial = f;
                    break;
                }
            }
        }

        if (fiducial == null) {
            hasValidTarget = false;
            return;
        }

        hasValidTarget = true;
        currentID = fiducial.getFiducialId();

        x_m = fiducial.getCameraPoseTargetSpace().getPosition().x;
        y_m = fiducial.getCameraPoseTargetSpace().getPosition().y;
        z_m = fiducial.getCameraPoseTargetSpace().getPosition().z; // forward distance

        AprilTagHeight = (z_m * Math.sin(90 - Math.atan(y_m / z_m)));
        //April tag face is tilted-key note
        //the sin function gets us the degree of camera to april tag relative to ground(ground=0)
        //multiply that by z(since its all tilted) to get actual vertical height of april tag

        flatDistance_m = Math.sqrt((x_m * x_m) + (z_m * z_m));
        //only usable for pollen detection on ground

    }

    private boolean isBlueTargetId(int fiducialId) {
        for (int targetId : BLUE_TARGET_ID) {
            if (fiducialId == targetId) {
                return true;
            }
        }
        return false;
    }
    private boolean isRedTargetId(int fiducialId) {
        for (int targetId : RED_TARGET_ID) {
            if (fiducialId == targetId) {
                return true;
            }
        }
        return false;
    }

    //getters:
    public boolean hasTarget() { return hasValidTarget; }

    public double getFlatDistance() { return flatDistance_m; }
    public double getX() { return x_m; }
    public double getY() { return y_m; }
    public double getZ() { return z_m; }
    //  public double getXField() { return fieldX; }
    //  public double getYField() { return fieldY; }
    public int getcurrentID() { return currentID; }
    public double getHeight(){return AprilTagHeight;}
}
//
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;

public class LimelightWrapper {

    private Limelight3A limelight;
    public static final int APRILTAG_PIPELINE = 0;
    public static final int POLLEN_PIPELINE = 1; // for  pollen detection
    private int currentPipeline = APRILTAG_PIPELINE;
    private boolean hasValidTarget = false;
    private double x_m = 0;
    private double y_m = 0;
    private double z_m = 0;
    private int currentID = 0;
    private double flatDistance_m;
    private Telemetry telemetry;
    private double AprilTagHeight;
    private int[]  BLUE_TARGET_ID = {38,39,40,41,42,43,44,45};
    private int[] RED_TARGET_ID = {30,31,32,33,34,35,36,37};

    private boolean hasValidPollen = false;  //for pollen detection
    private double pollenTx = 0;
    private double pollenTy = 0;
    private double pollenTa = 0;

    /*
    private final double GOAL_X_METERS = 12.6; //in inches-unconverted
    private final double GOAL_Y_METERS = 12.75; //in inches-unconverted
*/ //not sure about these
    public LimelightWrapper(Limelight3A limelight3A, Telemetry telemetry) {
        limelight = limelight3A;
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        this.telemetry = telemetry;
    }
    public void setPipeline(int pipelineIndex) {  //for april tag to pollen and vice versa
        if (currentPipeline != pipelineIndex) {
            limelight.pipelineSwitch(pipelineIndex);
            currentPipeline = pipelineIndex;
            hasValidTarget = false;
            hasValidPollen = false;
        }
    }//0 is April-Tag, 1 is Pollen

    public void update() {
        LLResult result = limelight.getLatestResult();
        telemetry.addData("Is there a limelight result", !(result == null));
        boolean targetFound;
        if (currentPipeline == POLLEN_PIPELINE) {
            targetFound = hasValidPollen;
        } else {
            targetFound = hasValidTarget;
        }
        telemetry.addData("Target Found", targetFound);


        if (result == null || !result.isValid()) {
            hasValidTarget = false;
            hasValidPollen = false;
            return;
        }

        if (currentPipeline == POLLEN_PIPELINE) {
            if (result.getTa() > 0) {
                hasValidPollen = true;
                pollenTx = result.getTx();
                pollenTy = result.getTy();
                pollenTa = result.getTa();
            } else {
                hasValidPollen = false;
            }
        } else {
            // --- APRILTAG DETECTION LOGIC ---
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials == null || fiducials.isEmpty()) {
                hasValidTarget = false;
                return;
            }

            LLResultTypes.FiducialResult fiducial = null;
            for (LLResultTypes.FiducialResult f : fiducials) {
                if (LLHiveTipDetection.blueMode && isBlueTargetId(f.getFiducialId())) {
                    fiducial = f;
                    break;
                }
                if (LLHiveTipDetection.redMode && isRedTargetId(f.getFiducialId())) {
                    fiducial = f;
                    break;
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
            z_m = fiducial.getCameraPoseTargetSpace().getPosition().z;
            AprilTagHeight = (z_m * Math.sin(90 - Math.atan(y_m / z_m)));
            //April tag face is tilted-key note
            //the sin function gets us the degree of camera to april tag relative to ground(ground=0)
            //multiply that by z(since its all tilted) to get actual vertical height of april tag
            flatDistance_m = Math.sqrt((x_m * x_m) + (z_m * z_m));
            //only usable for detection on ground

        }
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
    public int getCurrentPipeline() {
        return currentPipeline;
    }
    public boolean hasTarget() { return hasValidTarget; }

    public double getFlatDistance() { return flatDistance_m; }
    public double getX() { return x_m; }
    public double getY() { return y_m; }
    public double getZ() { return z_m; }

    public int getcurrentID() { return currentID; }
    public double getHeight(){return AprilTagHeight;}

//for pollen detection
    //remember its 2d and also the camera is the origin even tho its "target space" cuz its color
    public boolean hasPollen() { return hasValidPollen; }
    public double getPollenTx() { return pollenTx; }
    public double getPollenTy() { return pollenTy; }
    public double getPollenTa() { return pollenTa; }

    //when doing actual drving you can do that like move until ty is inside a specific range, then intake
    //ty and tx are degrees. for ty 0 deg is the straight line comin from lens and then u go up/down
    //to find range find out the degrees that is read when the pollen is at intake
}
package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;
import com.acmerobotics.dashboard.config.Config;


@Config
public class FlywheelFSM {

    public enum State {
        STOPPED,
        SPINNING_UP,
        AT_SPEED
    }

    public static double RESTART_DROP_RPM = 10.0;
    public static double CUTOFF_MARGIN_RPM = 5.0;

    public static double HOLD_KS = 0.0;
    public static double HOLD_KV = 0.00015;
    public static double RPM_TOLERANCE = 25.0;
    public static int AT_SPEED_LOOPS = 3;
    public static double STOPPED_RPM = 50.0;

    public static double NO_MOTION_TIMEOUT_MS = 1000.0;

    private final MotorEx motor;
    private final MotorWrapper flywheelMotor;
    private final Logger logger;

    private State state = State.STOPPED;

    private double targetRPM = 0.0;
    private double currentRPM = 0.0;
    private double motorPower = 0.0;

    private boolean fullPower = false;
    private int inToleranceCount = 0;

    private long noMotionSinceNs = 0;
    private String fault = "";

    public FlywheelFSM(HWMap hwMap, Logger logger) {

        this.logger = logger;
        motor = hwMap.getFlywheelMotor();

        flywheelMotor = new MotorWrapper(
                motor, false, 1, false);

        motor.stopMotor();

        motor.setRunMode(Motor.RunMode.RawPower);

        motor.motor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        motor.motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void setTargetRPM(double rpm) {

        targetRPM = Double.isFinite(rpm)
                ? Math.max(0.0, rpm)
                : 0.0;
    }

    public void updateState() {

        flywheelMotor.readVelocity();
        currentRPM = flywheelMotor.getRPM();

        if (targetRPM <= 0) {

            fullPower = false;
            inToleranceCount = 0;
            noMotionSinceNs = 0;
            fault = "";

            applyPower(0.0);

            state = Math.abs(currentRPM) < STOPPED_RPM
                    ? State.STOPPED
                    : State.SPINNING_UP;

            return;
        }

        if (!Double.isFinite(currentRPM)) {
            fault = "INVALID ENCODER";
        } else if (currentRPM < -STOPPED_RPM) {
            fault = "NEGATIVE ENCODER RPM";
        }

        if (!fault.isEmpty()) {

            fullPower = false;
            inToleranceCount = 0;
            state = State.SPINNING_UP;

            applyPower(0.0);
            return;
        }

        double error = targetRPM - currentRPM;

        double cutoff = Math.max(
                0.0, CUTOFF_MARGIN_RPM);

        double restart = Math.max(
                cutoff + 1.0, RESTART_DROP_RPM);

        // Bang-bang control with hysteresis
        if (error <= cutoff) {

            fullPower = false;

        } else if (error >= restart) {

            fullPower = true;
        }
        if (fullPower && currentRPM < STOPPED_RPM) {

            long now = System.nanoTime();

            if (noMotionSinceNs == 0) {
                noMotionSinceNs = now;
            }

            if ((now - noMotionSinceNs) / 1e6
                    >= NO_MOTION_TIMEOUT_MS) {

                fault = "NO ENCODER MOTION";

                fullPower = false;
                inToleranceCount = 0;
                state = State.SPINNING_UP;

                applyPower(0.0);
                return;
            }

        } else {

            noMotionSinceNs = 0;
        }

        double holdPower = Range.clip(
                HOLD_KS + HOLD_KV * targetRPM,
                0.0,
                0.95
        );

        if (fullPower) {
            applyPower(1.0);

        } else if (currentRPM >= targetRPM) {
            applyPower(0.0);

        } else {
            applyPower(holdPower);
        }
        if (Math.abs(error) <= RPM_TOLERANCE) {
            inToleranceCount++;
            state = inToleranceCount >= AT_SPEED_LOOPS
                    ? State.AT_SPEED
                    : State.SPINNING_UP;
        } else {
            inToleranceCount = 0;
            state = State.SPINNING_UP;
        }
    }

    private void applyPower(double power) {

        motorPower = Double.isFinite(power)
                ? Range.clip(power, 0.0, 1.0)
                : 0.0;
        motor.motor.setPower(motorPower);
    }

    public boolean AT_SPEED() {
        return state == State.AT_SPEED;
    }

    public boolean STOPPED() {
        return state == State.STOPPED;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getCurrentRPM() {
        return currentRPM;
    }

    public double getRPMError() {
        return targetRPM - currentRPM;
    }

    public double getMotorPower() {
        return motorPower;
    }

    public boolean isBoostActive() {
        return fullPower;
    }

    public String getFault() {
        return fault;
    }

    public String getControlMode() {

        if (!fault.isEmpty()) {
            return "FAULT";
        }

        if (targetRPM <= 0) {
            return "DISABLED";
        }

        if (fullPower) {
            return "FULL POWER";
        }

        if (motorPower > 0) {
            return "HOLDING";
        }

        return "COASTING";
    }

    public void log() {

        logger.log("<font color='yellow'>----------FLYWHEEL----------</font>", "", Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel state", state, Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel target RPM", String.format("%.0f", targetRPM), Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel current RPM", String.format("%.0f", currentRPM), Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel error", String.format("%.0f", getRPMError()), Logger.LogLevels.DEBUG);
        logger.log("Flywheel power", motorPower, Logger.LogLevels.DEBUG);
        logger.log("Flywheel fault", fault, Logger.LogLevels.DEBUG);
    }
}
package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;

@Config
public class FlywheelFSM {

    public enum State {
        STOPPED,
        RAMPING_UP,
        MOVING_AT_SPEED
    }

    public static double vP = 4, vI = 5, vD = 0;
    public static double kS = 0, kV = 2.6, kA = 0;
    public static double BUFFER = 0.9;

    public static double RPM_TOLERANCE = 75;
    public static double ZERO_RPM_DEADBAND = 50;

    private final MotorEx motor;
    private final MotorWrapper flywheelMotor;
    private final Logger logger;

    private State state = State.STOPPED;
    private double targetRPM = 0;
    private double currentRPM = 0;

    public FlywheelFSM(HWMap hwMap, Logger logger) {
        this.logger = logger;
        motor = hwMap.getFlywheelMotor();
        flywheelMotor = new MotorWrapper(motor, true, 1, false);
        motor.setBuffer(BUFFER);
        motor.stopMotor();
    }

    public void setTargetRPM(double rpm) {
        if (!Double.isFinite(rpm)) {
            targetRPM = 0;
            return;
        }

        targetRPM = Math.max(0, rpm);
    }

    public void updateState() {
        flywheelMotor.readVelocity();
        currentRPM = flywheelMotor.getRPM();

        motor.setBuffer(BUFFER);
        flywheelMotor.setVelocityConstants(vP, vI, vD, kS, kV, kA);

        if (targetRPM <= 0) {
            motor.stopMotor();
        } else {
            flywheelMotor.setRPM(targetRPM);
        }

        if (Math.abs(currentRPM) <= ZERO_RPM_DEADBAND) {
            state = State.STOPPED;
        } else if (currentRPM > targetRPM + RPM_TOLERANCE) {
            state = State.RAMPING_UP;
        } else if (Math.abs(currentRPM - targetRPM) <= RPM_TOLERANCE) {
            state = State.MOVING_AT_SPEED;
        } else {
            state = State.RAMPING_UP;
        }
    }

    public State getState() {
        return state;
    }

    public boolean AT_SPEED() {
        return state == State.MOVING_AT_SPEED;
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

    public void log() {
        logger.log("<font color='yellow'>----------FLYWHEEL----------</font>", "", Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel state", state, Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel target RPM", String.format("%.0f", targetRPM), Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel current RPM", String.format("%.0f", currentRPM), Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel error", String.format("%.0f", targetRPM - currentRPM), Logger.LogLevels.DEBUG);
    }
}
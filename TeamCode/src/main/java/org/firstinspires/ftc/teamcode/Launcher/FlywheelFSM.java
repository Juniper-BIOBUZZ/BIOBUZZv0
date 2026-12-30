package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;

@Config
public class FlywheelFSM {

    public enum State {
        STOPPED,
        SPINNING_UP,
        AT_SPEED
    }

    private static final double MOTOR_REVS_PER_FLYWHEEL_REV = 3.0 / 2.0;

    public static double RESTART_DROP_RPM = 5.0;
    public static double RPM_TOLERANCE = 75.0;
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

    private boolean fullPower;
    private int inToleranceCount = 0;

    private long noMotionSinceNs = 0;
    private String fault = "";

    public FlywheelFSM(HWMap hwMap, Logger logger) {
        this.logger = logger;

        motor = hwMap.getFlywheelMotor();

        motor.stopMotor();
        motor.motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        flywheelMotor = new MotorWrapper(motor, false, 1, false);
    }

    public FlywheelFSM(HWMap hwMap, Logger logger,
                       VoltageSensor voltageSensor) {
        this(hwMap, logger);
    }

    public void setTargetRPM(double rpm) {
        double next = Double.isFinite(rpm) ? Math.max(0, rpm) : 0;

        if (Math.abs(next - targetRPM) > RPM_TOLERANCE) {
            inToleranceCount = 0;
        }

        targetRPM = next;
    }

    public void stop() {
        targetRPM = 0;
        fullPower = false;

        motor.stopMotor();

        motorPower = 0;
        inToleranceCount = 0;
        noMotionSinceNs = 0;
        fault = "";

        state = Math.abs(currentRPM) < STOPPED_RPM
                ? State.STOPPED : State.SPINNING_UP;
    }

    public void updateState() {
        flywheelMotor.readVelocity();

        currentRPM = flywheelMotor.getRPM()
                / MOTOR_REVS_PER_FLYWHEEL_REV;

        if (targetRPM <= 0) {
            stop();
            return;
        }

        if (!Double.isFinite(currentRPM)) {
            fault = "INVALID ENCODER";
        } else if (currentRPM < -STOPPED_RPM) {
            fault = "NEGATIVE ENCODER RPM";
        } else if (currentRPM < STOPPED_RPM
                && targetRPM >= STOPPED_RPM) {

            long now = System.nanoTime();

            if (noMotionSinceNs == 0) {
                noMotionSinceNs = now;
            }

            if ((now - noMotionSinceNs) / 1e6 >= NO_MOTION_TIMEOUT_MS) {
                fault = "NO ENCODER MOTION";
            }
        } else {
            noMotionSinceNs = 0;
        }

        if (!fault.isEmpty()) {
            fullPower = false;
            motor.stopMotor();
            motorPower = 0;
            inToleranceCount = 0;
            state = State.SPINNING_UP;
            return;
        }

        double drop = RESTART_DROP_RPM;

        if (!Double.isFinite(drop) || drop <= 0) {
            drop = 5.0;
        }

        if (currentRPM >= targetRPM) {
            fullPower = false;
        } else if (getRPMError() >= Math.min(drop, targetRPM)) {
            fullPower = true;
        }

        motorPower = fullPower ? 1.0 : 0.0;

        motor.motor.setPower(motorPower);

        inToleranceCount = Math.abs(getRPMError()) <= RPM_TOLERANCE
                ? inToleranceCount + 1 : 0;

        state = inToleranceCount >= Math.max(1, AT_SPEED_LOOPS)
                ? State.AT_SPEED : State.SPINNING_UP;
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
        if (!fault.isEmpty()) return "FAULT";
        if (targetRPM <= 0) return "DISABLED";
        return fullPower ? "FULL POWER" : "COAST";
    }

    public void log() {
        logger.log("<font color='yellow'>----------FLYWHEEL----------</font>",
                "", Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel state", state, Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel mode", getControlMode(), Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel target RPM", targetRPM, Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel current RPM", currentRPM, Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel error", getRPMError(), Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel power", motorPower, Logger.LogLevels.PRODUCTION);
        logger.log("Flywheel fault", fault, Logger.LogLevels.DEBUG);
    }
}
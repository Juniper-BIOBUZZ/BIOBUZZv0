package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;

@Config
public class TurretFSM {
    public enum State {
        MOVING_TO_POS,
        AT_POS
    }

    public static double gearRatio = 13.0 / 65.0;
    public static boolean INVERT_MOTOR = false;

    public static double P = 0.015;
    public static double POS_TOLERANCE = 2;
    public static double POWER_CAP = 0.4;

    public static double MAX_ANGLE = 0;
    public static double MIN_ANGLE = -265;
    public static double TARGET_MARGIN = 3;

    private final MotorWrapper turretMotor;
    private final Logger logger;

    private State state = State.MOVING_TO_POS;
    private double target = 0;
    private double currentPos = 0;

    public TurretFSM(HWMap hwMap, Logger logger) {
        this.logger = logger;
        hwMap.getTurretMotor().setInverted(INVERT_MOTOR);
        hwMap.getTurretMotor().setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        turretMotor = new MotorWrapper(hwMap.getTurretMotor(), false, gearRatio, false);
        turretMotor.resetEncoder();
        turretMotor.set(0);
    }

    public static double minTarget() {
        return MIN_ANGLE + TARGET_MARGIN;
    }

    public static double maxTarget() {
        return MAX_ANGLE - TARGET_MARGIN;
    }

    public void setTargetAngle(double angle) {
        target = Range.clip(angle, minTarget(), maxTarget());
    }

    public void updateState() {
        updateState(true);
    }

    public void updateState(boolean trackingValid) {
        turretMotor.readPosition();
        currentPos = turretMotor.getScaledPos();

        if (!trackingValid) {
            turretMotor.set(0);
            state = State.MOVING_TO_POS;
            return;
        }

        double error = target - currentPos;

        if (Math.abs(error) <= POS_TOLERANCE) {
            state = State.AT_POS;
            turretMotor.set(0);
        } else {
            state = State.MOVING_TO_POS;
            double power = Range.clip(P * error, -POWER_CAP, POWER_CAP);
            turretMotor.set(power);
        }
    }

    public State getState() {
        return state;
    }

    public boolean ALIGNED() {
        return state == State.AT_POS;
    }

    public double getCurrentAngle() {
        return currentPos;
    }

    public double getTargetAngle() {
        return target;
    }

    public void log() {
        logger.log("<font color='yellow'>----------TURRET----------</font>", "", Logger.LogLevels.PRODUCTION);
        logger.log("Turret state", state, Logger.LogLevels.PRODUCTION);
        logger.log("Turret target angle", String.format("%.1f", target), Logger.LogLevels.PRODUCTION);
        logger.log("Turret current angle", String.format("%.1f", currentPos), Logger.LogLevels.PRODUCTION);
        logger.log("Turret error", String.format("%.1f", target - currentPos), Logger.LogLevels.DEBUG);
    }
}
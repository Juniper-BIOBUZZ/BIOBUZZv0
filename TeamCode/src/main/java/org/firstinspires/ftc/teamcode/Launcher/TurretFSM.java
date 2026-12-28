package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;

@Config
public class TurretFSM {

    public enum State {
        ALIGNING,
        ALIGNED,
        FAULTED
    }

    public static double gearRatio = 15.0 / 74.0;
    public static boolean INVERT_MOTOR = false;

    public static double P = 0.015, I = 0, D = 0.0007, F = 0.15;

    public static double TOLERANCE = 1;
    public static double STOPPED_SPEED = 20;
    public static double POWER_CAP = 0.4;

    public static double MAX_ANGLE = 185.0;
    public static double MIN_ANGLE = -185.0;
    public static double TARGET_MARGIN = 2.0;

    public static double SLOW_ZONE = 35;
    public static double MIN_SLOW_POWER = 0.2;

    public static double LOOKAHEAD_S = 0.05;
    public static double TARGET_LEAD_S = 0.06;
    public static double MAX_TARGET_LEAD_DEG = 3.0;

    public static double CHECK_POWER = 0.3;
    public static double STALL_DETECT_S = 0.10;

    private static final double STALL_RETRY_S = 0.25;

    public static double POWER_SLEW = 4.0;

    private static final double MAX_SLEW_DT = 0.05;

    private final MotorWrapper turretMotor;
    private final Logger logger;
    private final PIDController pid;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime noMotionTimer = new ElapsedTime();

    private State state = State.ALIGNING;

    private double target = 0;
    private double currentPos = 0;
    private double velocity = 0;
    private double predictedPos = 0;

    private double lastPower = 0;
    private double lastTicks = 0;

    private double previousTarget = Double.NaN;
    private double targetRate = 0;

    private boolean stallPause = false;

    private String faultReason = "none";
    private String limitedBy = "none";

    public TurretFSM(HWMap hwMap, Logger logger) {

        this.logger = logger;

        hwMap.getTurretMotor().setInverted(INVERT_MOTOR);
        hwMap.getTurretMotor().setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        turretMotor = new MotorWrapper(hwMap.getTurretMotor(), false, gearRatio, false);

        turretMotor.resetEncoder();
        turretMotor.set(0);

        lastTicks = turretMotor.readandGetPosTicks();

        pid = new PIDController(P, I, D);

        loopTimer.reset();
        noMotionTimer.reset();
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

        double dt = loopTimer.seconds();
        loopTimer.reset();

        turretMotor.readPosition();
        turretMotor.readVelocity();

        currentPos = turretMotor.getScaledPos();
        velocity = turretMotor.getVelocity() / turretMotor.getTicksPerRev() * 360.0 * gearRatio;
        predictedPos = currentPos + velocity * LOOKAHEAD_S;

        if (!Double.isFinite(currentPos) || !Double.isFinite(velocity)) {

            turretMotor.set(0);

            lastPower = 0;
            previousTarget = Double.NaN;
            targetRate = 0;

            noMotionTimer.reset();
            pid.reset();

            state = State.FAULTED;
            faultReason = "invalid encoder reading";
            limitedBy = "encoder fault";

            return;
        }

        if (state == State.FAULTED) {
            state = State.ALIGNING;
            faultReason = "none";
            pid.reset();
        }

        if (!trackingValid || !Double.isFinite(target)) {

            previousTarget = Double.NaN;
            targetRate = 0;

            turretMotor.set(0);

            lastPower = 0;
            stallPause = false;

            noMotionTimer.reset();
            pid.reset();

            limitedBy = "tracking lost";
            state = State.ALIGNING;

            return;
        }

        if (pauseForStall()) {

            turretMotor.set(0);

            lastPower = 0;
            previousTarget = Double.NaN;
            targetRate = 0;

            state = State.ALIGNING;
            limitedBy = "stall retry";

            return;
        }

        // Predict movement of the requested target
        double lead = 0;

        if (Double.isFinite(previousTarget) && dt >= 0.002 && dt <= 0.1) {

            double change = target - previousTarget;

            if (Math.abs(change) <= 20) {

                double measuredRate = Range.clip(change / dt, -360, 360);

                targetRate += 0.25 * (measuredRate - targetRate);

                lead = Range.clip(targetRate * TARGET_LEAD_S, -MAX_TARGET_LEAD_DEG, MAX_TARGET_LEAD_DEG);

            } else {
                targetRate = 0;
            }

        } else {
            targetRate = 0;
        }

        previousTarget = target;

        double aimingTarget = Range.clip(target + lead, minTarget(), maxTarget());

        double error = aimingTarget - currentPos;

        boolean stopped = Math.abs(velocity) < STOPPED_SPEED;

        // Continuous PID tracking
        pid.setPID(P, I, D);
        pid.setTolerance(TOLERANCE);

        double requested = pid.calculate(currentPos, aimingTarget);

        if (Math.abs(error) < TOLERANCE && stopped) {
            requested = 0;
        } else if (Math.abs(error) >= TOLERANCE && stopped) {
            requested += F * Math.signum(error);
        }

        double power = applyHardstops(requested, dt);

        turretMotor.set(power);

        lastPower = power;

        state = Math.abs(target - currentPos) < TOLERANCE && Math.abs(lead) < TOLERANCE && stopped
                ? State.ALIGNED : State.ALIGNING;
    }

    private boolean pauseForStall() {

        double ticks = turretMotor.readandGetPosTicks();

        if (stallPause) {

            lastTicks = ticks;

            if (stallTimer.seconds() < STALL_RETRY_S) {
                return true;
            }

            stallPause = false;

            noMotionTimer.reset();
            pid.reset();

            return false;
        }

        if (Math.abs(lastPower) < CHECK_POWER || ticks != lastTicks) {

            noMotionTimer.reset();

        } else if (noMotionTimer.seconds() >= STALL_DETECT_S) {

            stallPause = true;

            stallTimer.reset();
            noMotionTimer.reset();

            lastTicks = ticks;

            return true;
        }

        lastTicks = ticks;

        return false;
    }

    private double applyHardstops(double requested, double dt) {

        double power = Range.clip(requested, -POWER_CAP, POWER_CAP);

        limitedBy = "none";

        double step = POWER_SLEW * Math.min(dt, MAX_SLEW_DT);

        double maxMagnitude = Math.signum(power) == Math.signum(lastPower)
                ? Math.abs(lastPower) + step : step;

        if (Math.abs(power) > maxMagnitude) {
            power = Math.signum(power) * maxMagnitude;
            limitedBy = "slew";
        }

        double cap = POWER_CAP;

        if (power > 0) cap = zoneCap(MAX_ANGLE - predictedPos);
        if (power < 0) cap = zoneCap(predictedPos - MIN_ANGLE);

        if (Math.abs(power) > cap) {
            power = Math.signum(power) * cap;
            limitedBy = "slow zone";
        }

        if (power > 0 && (predictedPos >= MAX_ANGLE || currentPos >= MAX_ANGLE)) {
            power = 0;
            limitedBy = "positive limit";
        }

        if (power < 0 && (predictedPos <= MIN_ANGLE || currentPos <= MIN_ANGLE)) {
            power = 0;
            limitedBy = "negative limit";
        }

        return power;
    }

    private double zoneCap(double distToLimit) {

        if (distToLimit <= 0) return 0;
        if (distToLimit >= SLOW_ZONE) return POWER_CAP;

        return MIN_SLOW_POWER + (POWER_CAP - MIN_SLOW_POWER) * (distToLimit / SLOW_ZONE);
    }

    public boolean ALIGNED() {
        return state == State.ALIGNED;
    }

    public boolean FAULTED() {
        return state == State.FAULTED;
    }

    public String getFaultReason() {
        return faultReason;
    }

    public double getCurrentAngle() {
        return currentPos;
    }

    public double getTargetAngle() {
        return target;
    }

    public void log() {
        logger.log("<font color='yellow'>----------TURRET----------</font>", "", Logger.LogLevels.PRODUCTION);
        logger.log("Turret state", state == State.FAULTED ? "FAULTED - " + faultReason : state, Logger.LogLevels.PRODUCTION);
        logger.log("Turret target angle", String.format("%.2f", target), Logger.LogLevels.PRODUCTION);
        logger.log("Turret current angle", String.format("%.2f", currentPos), Logger.LogLevels.PRODUCTION);
        logger.log("Turret error", String.format("%.2f", target - currentPos), Logger.LogLevels.PRODUCTION);
        logger.log("Turret velocity", String.format("%.1f", velocity), Logger.LogLevels.DEBUG);
        logger.log("Turret power", String.format("%.2f", lastPower), Logger.LogLevels.DEBUG);
        logger.log("Turret limited by", limitedBy, Logger.LogLevels.DEBUG);
    }
}
package org.firstinspires.ftc.teamcode.Transfer;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;

@Config
public class TransferMotorFSM {

    public enum State {
        STOPPED,
        RAMPING_UP,
        INTAKING,
        EJECTING,
        BALL_HELD
    }

    private final Telemetry telemetry;
    private final MotorWrapper transferMotor;

    public double currentVelocity = 0;

    public static double targetVelocity;

    public static double power = 0.8;
    public static double movePower = 1;
    public static double stopPower = 0;

    public static double moveRPM = 700;

    public static double kS = 0, kV = 1.5, kA = 0;
    public static double p = 0.15, i = 0, d = 0;

    public static double BALL_DETECT_TIME = 0.10;
    public static double STARTUP_IGNORE_TIME = 0.20;

    public static State State;

    private final ElapsedTime startupTimer = new ElapsedTime();
    private final ElapsedTime detectionTimer = new ElapsedTime();

    private boolean ballHeld = false;
    private boolean detectingBall = false;
    private boolean running = false;
    private boolean gateOpen = false;

    private double currentAmps = 0;

    public TransferMotorFSM(NewIntakeTransferHWmap hwMap, Telemetry telemetry) {
        transferMotor = new MotorWrapper(hwMap.getTransferMotor(), true, 1, false);
        this.telemetry = telemetry;

        targetVelocity = moveRPM;
        State = State.RAMPING_UP;

        transferMotor.set(0);
    }

    public void updateState() {
        updateState(GateFSM.targetPosition == GateFSM.positionUp);
    }

    public void updateState(boolean gateOpen) {

        this.gateOpen = gateOpen;

        transferMotor.readVelocity();

        currentVelocity = transferMotor.getRPM();
        currentAmps = transferMotor.getCurrent();

        if (gateOpen) {
            ballHeld = false;
            detectingBall = false;
        }

        if (!Double.isFinite(currentAmps) || !Double.isFinite(targetVelocity)) {
            transferMotor.set(0);
            running = false;
            detectingBall = false;
            State = State.STOPPED;
            log();
            return;
        }

        if (targetVelocity == 0) {
            transferMotor.set(0);
            running = false;
            detectingBall = false;
            State = State.STOPPED;
            log();
            return;
        }

        if (targetVelocity < 0) {
            ballHeld = false;
            detectingBall = false;
        }

        if (ballHeld && !gateOpen) {
            transferMotor.set(0);
            running = false;
            State = State.BALL_HELD;
            log();
            return;
        }

        if (!running) {
            startupTimer.reset();
            detectingBall = false;
            running = true;
        }

        if (!gateOpen && targetVelocity > 0 && startupTimer.seconds() >= STARTUP_IGNORE_TIME) {

            if (currentAmps >= TransferFSM.currentLimit) {

                if (!detectingBall) {
                    detectionTimer.reset();
                    detectingBall = true;
                }

                if (detectionTimer.seconds() >= BALL_DETECT_TIME) {
                    ballHeld = true;
                    detectingBall = false;
                    running = false;

                    transferMotor.set(0);

                    State = State.BALL_HELD;
                    log();
                    return;
                }

            } else {
                detectingBall = false;
            }

        } else {
            detectingBall = false;
        }

        updatePID();

        if (targetVelocity < 0) {
            State = State.EJECTING;
        } else if (startupTimer.seconds() < STARTUP_IGNORE_TIME) {
            State = State.RAMPING_UP;
        } else {
            State = State.INTAKING;
        }

        log();
    }

    public void updatePID() {

        if (targetVelocity == 0 || !Double.isFinite(targetVelocity)
                || !Double.isFinite(currentAmps) || (ballHeld && !gateOpen)) {
            transferMotor.set(0);
            return;
        }

        transferMotor.setVelocityConstants(p, i, d, kS, kV, kA);
        transferMotor.setRPM(targetVelocity);
    }

    public void move() {
        power = movePower;
        targetVelocity = moveRPM;
    }

    public void stop() {
        power = stopPower;
        targetVelocity = 0;
        running = false;
        detectingBall = false;
        transferMotor.set(0);
        State = State.STOPPED;
    }

    public double getCurrent() {
        return currentAmps;
    }

    public boolean BALL_HELD() {
        return ballHeld;
    }

    public boolean RAMPING_UP() {
        return State == State.RAMPING_UP;
    }

    public boolean INTAKING() {
        return State == State.INTAKING;
    }

    public boolean EJECTING() {
        return State == State.EJECTING;
    }

    public boolean STOPPED() {
        return State == State.STOPPED || State == State.BALL_HELD;
    }

    private void log() {
        telemetry.addData("Transfer state", State);
        telemetry.addData("Transfer RPM", "%.0f", currentVelocity);
        telemetry.addData("Transfer current", "%.2f A", currentAmps);
        telemetry.addData("Ball held", ballHeld);
    }
}
package org.firstinspires.ftc.teamcode.Transfer;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;


@Config
public class TransferMotorFSM {

    public enum State {
        STOPPED,
        RAMPING_UP,
        INTAKING,
        EJECTING
    }

    private Telemetry telemetry;
    private MotorWrapper transferMotor;
    public double currentVelocity = 700;

    public static double targetVelocity;

    public static double power = 0.8;
    public static double movePower = 1;
    public static double stopPower = 0;

    public static double moveRPM = 700;
    public static double kS = 0, kV = 1.5, kA = 0;
    public static double p = 0.15, i = 0, d = 0;

    public static State State;

    public TransferMotorFSM(NewIntakeTransferHWmap hwMap, Telemetry telemetry) {
        transferMotor = new MotorWrapper(hwMap.getTransferMotor(), true, 1, false);
        this.telemetry = telemetry;
        targetVelocity = moveRPM;
        State = State.RAMPING_UP;
    }

    public void updateState() {
        transferMotor.readVelocity();
        updatePID();

        if (targetVelocity == 0 && Math.abs(currentVelocity) < 10) {
            State = State.STOPPED;
        } else if (targetVelocity > 0 && currentVelocity < 500) {
            State = State.RAMPING_UP;
        } else if (currentVelocity > 0) {
            State = State.INTAKING;
        } else if (currentVelocity < 0) {
            State = State.EJECTING;
        }

        telemetry.addData("Current State ", State);
        telemetry.addData("Velocity ", currentVelocity);
        telemetry.addData("Current (amps)", transferMotor.getCurrent());

    }

    public void updatePID() {
        transferMotor.setVelocityConstants(p, i, d, kS, kV, kA);
        currentVelocity = transferMotor.getVelocity();
        if (targetVelocity == 0) {
            transferMotor.set(0);
        } else {
            transferMotor.setRPM(targetVelocity);
        }
    }

    public void move() {
        power = movePower;
        targetVelocity = moveRPM;
    }

    public void stop() {
        power = stopPower;
        targetVelocity = 0;
        transferMotor.set(0);
    }

    public double getCurrent() {
        return transferMotor.getCurrent();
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
        return State == State.STOPPED;
    }
}
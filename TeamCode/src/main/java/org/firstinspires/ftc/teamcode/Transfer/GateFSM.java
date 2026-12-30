package org.firstinspires.ftc.teamcode.Transfer;

import com.acmerobotics.dashboard.config.Config;

import com.arcrobotics.ftclib.util.Timing;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Core.ServoWrapper;

import java.util.concurrent.TimeUnit;

@Config
public class GateFSM {

    public enum State {
        MOVING_TO_POSITION,
        AT_UP,
        AT_DOWN,
    }

    private Telemetry telemetry;
    private ServoWrapper transferServo;
    public State currentState;
    public static double positionUp = 0.55;
    public static double positionDown = 0.22;
    public static double targetPosition = positionDown;
    static Timing.Timer transferPostitionTimer;
    public Logger logger;

    public GateFSM(NewIntakeTransferHWmap intaketransferhwmap, Telemetry telemetry) {
        transferServo = new ServoWrapper(intaketransferhwmap.getTransferServo());
        transferPostitionTimer = new Timing.Timer(1, TimeUnit.SECONDS);
        this.logger = logger;
        this.telemetry = telemetry;
        transferServo.setDirection(Servo.Direction.REVERSE);
        currentState = State.AT_DOWN;
        targetPosition = positionDown;
        transferServo.setPosition(positionDown);
    }

    public void updateState() {

        double percentError = Math.abs((transferServo.getPosition() - targetPosition) / targetPosition);
        if (/*!transferPostitionTimer.isTimerOn() &&*/ percentError >= 0.001) {
            currentState = State.MOVING_TO_POSITION;
            transferServo.setPosition(targetPosition);
            transferPostitionTimer.start();
        }

/*        if (transferPostitionTimer.done()) {
            transferPostitionTimer.pause();
            if (currentState == State.AT_UP) {
                targetPosition = positionDown;
            }
        }*/


        if (targetPosition == positionUp) {
            currentState = State.AT_UP;
        }

        if (targetPosition == positionDown) {
            currentState = State.AT_DOWN;
        }
    }

    public boolean AT_DOWN() {
        return currentState == State.AT_DOWN;
    }

    public boolean AT_UP() {
        return currentState == State.AT_UP;
    }

    public void MoveUp() {
        targetPosition = positionUp;
    }

    public void MoveDown() {
        targetPosition = positionDown;
    }

    public void log() {
        logger.log("Target Position ", targetPosition, Logger.LogLevels.DEBUG);
        logger.log("ServoFSM State ", currentState, Logger.LogLevels.DEBUG);
    }
}
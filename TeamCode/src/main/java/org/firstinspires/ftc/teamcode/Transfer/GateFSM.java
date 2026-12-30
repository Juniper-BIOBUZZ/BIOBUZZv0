package org.firstinspires.ftc.teamcode.Transfer;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Core.ServoWrapper;

@Config
public class GateFSM {
    public enum State { MOVING_TO_POSITION, AT_UP, AT_DOWN }

    public static double positionUp = 0.5;
    public static double positionDown = 0.15;
    public static double targetPosition = positionDown;
    public State currentState;

    private final ServoWrapper transferServo;
    private final Telemetry telemetry;

    public GateFSM(NewIntakeTransferHWmap hwMap, Telemetry telemetry) {
        transferServo = new ServoWrapper(hwMap.getTransferServo());
        this.telemetry = telemetry;
        MoveDown();
        updateState();
    }

    public void MoveUp() { targetPosition = positionUp; }
    public void MoveDown() { targetPosition = positionDown; }

    public void updateState() {
        transferServo.setPosition(targetPosition);
        if (targetPosition == positionDown) currentState = State.AT_DOWN;
        else if (targetPosition == positionUp) currentState = State.AT_UP;
        else currentState = State.MOVING_TO_POSITION;
    }

    public boolean AT_UP() { return currentState == State.AT_UP; }
    public boolean AT_DOWN() { return currentState == State.AT_DOWN; }

    public void log() {
        telemetry.addData("Gate target", targetPosition);
        telemetry.addData("Gate command", currentState);
    }
}

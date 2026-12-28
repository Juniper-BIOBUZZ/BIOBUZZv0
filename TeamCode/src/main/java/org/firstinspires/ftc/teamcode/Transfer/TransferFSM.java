package org.firstinspires.ftc.teamcode.Transfer;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.util.Timing;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;

@Config
public class TransferFSM {

    public enum State {
        MOVING_DOWN,
        MOVING_UP,
        START_TO_MOVE,
        INTAKING,
        STOPPING,
        AT_DOWN,
        AT_UP,
        START_TO_INTAKE,
        STOPPED,
    }

    private State currentState = State.START_TO_INTAKE;
    private Telemetry telemetry;
    private GateFSM transferServoFSM;
    private TransferMotorFSM Belt;
    public static double currentLimit = 1.0;
    public static Timing.Timer autoMoveTimer;
    /*   public Logger logger;*/

    public TransferFSM(NewIntakeTransferHWmap hardwareMap, Telemetry telemetry) {
        Belt = new TransferMotorFSM(hardwareMap, telemetry);
        /*        this.logger = logger;*/
        transferServoFSM = new GateFSM(hardwareMap, telemetry);
        /*autoMoveTimer = new Timing.Timer(3, TimeUnit.SECONDS);*/
    }

    public void updateState(boolean Right_Bumper, boolean D_Pad_Left_Press) {
        Belt.updateState();
        transferServoFSM.updateState();
        findTargetState(Right_Bumper, D_Pad_Left_Press);

        switch (currentState) {

            case START_TO_MOVE:
            case START_TO_INTAKE:
            case INTAKING:
            case AT_UP:
                Belt.move();
                if (Belt.INTAKING()) {
                    currentState = State.INTAKING;
                }
                break;

            case MOVING_DOWN:
                transferServoFSM.MoveDown();
                if (transferServoFSM.AT_DOWN()) {
                    currentState = State.AT_DOWN;
                }
                break;

            case MOVING_UP:
                transferServoFSM.MoveUp();
                if (transferServoFSM.AT_UP()) {
                    currentState = State.AT_UP;
                }
                break;

            case STOPPING:
                Belt.stop();
                if (Belt.STOPPED()) {
                    currentState = State.STOPPED;
                }
                break;
        }
    }

    public void findTargetState(boolean Right_Bumper, boolean D_Pad_Left_Press) {

        if (D_Pad_Left_Press && Belt.INTAKING()) {
            currentState = State.STOPPING;
        }
        if (D_Pad_Left_Press && Belt.STOPPED()) {
            currentState = State.START_TO_INTAKE;
        }
        if (Right_Bumper && transferServoFSM.AT_UP()) {
            currentState = State.MOVING_DOWN;

        }
        if (Right_Bumper && transferServoFSM.AT_DOWN()) {
            currentState = State.MOVING_UP;
        }

        if (transferServoFSM.AT_UP() && Belt.STOPPED() && Belt.getCurrent() < currentLimit) {
            currentState = State.START_TO_INTAKE;
        }

        if (Belt.INTAKING() && Belt.getCurrent() >= currentLimit) {
            currentState = State.STOPPING;
        }
    }
}
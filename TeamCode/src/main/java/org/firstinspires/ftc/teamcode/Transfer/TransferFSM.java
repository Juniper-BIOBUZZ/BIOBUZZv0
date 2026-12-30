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
        BALL_HELD
    }

    private State currentState = State.START_TO_INTAKE;

    private final GateFSM transferServoFSM;
    private final TransferMotorFSM Belt;

    public static double currentLimit = 0.8;
    public static Timing.Timer autoMoveTimer;

    private boolean beltEnabled = true;

    public TransferFSM(NewIntakeTransferHWmap hardwareMap, Telemetry telemetry) {
        Belt = new TransferMotorFSM(hardwareMap, telemetry);
        transferServoFSM = new GateFSM(hardwareMap, telemetry);
    }

    public void updateState(boolean Right_Bumper, boolean D_Pad_Left_Press) {

        findTargetState(Right_Bumper, D_Pad_Left_Press);

        transferServoFSM.updateState();

        if (!beltEnabled) {
            Belt.stop();
        }

        Belt.updateState(transferServoFSM.AT_UP());

        if (!beltEnabled || TransferMotorFSM.targetVelocity == 0) {
            currentState = State.STOPPED;
        } else if (Belt.BALL_HELD()) {
            currentState = State.BALL_HELD;
        } else if (Belt.RAMPING_UP()) {
            currentState = State.START_TO_INTAKE;
        } else if (Belt.INTAKING()) {
            currentState = State.INTAKING;
        } else {
            currentState = State.STOPPED;
        }
    }

    public void findTargetState(boolean Right_Bumper, boolean D_Pad_Left_Press) {

        if (D_Pad_Left_Press) {

            beltEnabled = !beltEnabled;

            if (beltEnabled) {
                Belt.move();
            } else {
                Belt.stop();
            }
        }

        if (Right_Bumper) {

            if (transferServoFSM.AT_UP()) {
                transferServoFSM.MoveDown();
            } else {
                transferServoFSM.MoveUp();
            }
        }
    }
}
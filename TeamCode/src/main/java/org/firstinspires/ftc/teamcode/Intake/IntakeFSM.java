package org.firstinspires.ftc.teamcode.Intake;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Transfer.TransferFSM;

public class IntakeFSM {

    enum State {
        RAMPING_UP_TO_INTAKE,
        RAMPING_UP_TO_EJECT,
        STOPPING,
        READY_TO_INTAKE,
        EJECTING,
        STOPPED
    }

    private RollerFSM Roller;
    private State currentState = State.RAMPING_UP_TO_INTAKE;
    private Telemetry telemetry;
    Logger logger;

    public IntakeFSM(
            NewIntakeTransferHWmap hardwareMap,
            Telemetry telemetry,
            TransferFSM transferFSM
    ) {
        Roller = new RollerFSM(hardwareMap, telemetry);
        this.telemetry = telemetry;
    }

    public void updateState(boolean YPress, boolean D_Pad_Left_Press) {
        Roller.updateState();
        findTargetState(YPress, D_Pad_Left_Press);

        switch (currentState) {
            case RAMPING_UP_TO_EJECT:
                Roller.eject();

                if (Roller.EJECTING()) {
                    currentState = State.EJECTING;
                }
                break;

            case RAMPING_UP_TO_INTAKE:
                Roller.intake();

                if (Roller.INTAKING()) {
                    currentState = State.READY_TO_INTAKE;
                }
                break;

            case STOPPING:
                Roller.stop();

                if (Roller.STOPPED()) {
                    currentState = State.STOPPED;
                }
                break;
        }

        telemetry.addData("Current State ", currentState);
    }

    public void findTargetState(
            boolean YPress,
            boolean D_Pad_Left_Press
    ) {
        if (YPress) {
            if (currentState == State.EJECTING
                    || currentState == State.RAMPING_UP_TO_EJECT) {
                currentState = State.RAMPING_UP_TO_INTAKE;
            } else {
                currentState = State.RAMPING_UP_TO_EJECT;
            }
        }
        if (D_Pad_Left_Press
                && (currentState == State.READY_TO_INTAKE
                || currentState == State.EJECTING)) {
            currentState = State.STOPPING;
        } else if (D_Pad_Left_Press
                && currentState == State.STOPPED) {
            currentState = State.RAMPING_UP_TO_INTAKE;
        }
    }

    public void forceStop() {
        Roller.stop();
        currentState = State.STOPPING;
    }

    public void intake() {
        Roller.intake();
        currentState = State.RAMPING_UP_TO_INTAKE;
    }

    public boolean isStopped() {
        return currentState == State.STOPPED
                || currentState == State.STOPPING;
    }

    public boolean isIntaking() {
        return currentState == State.RAMPING_UP_TO_INTAKE || currentState == State.READY_TO_INTAKE;
    }
}

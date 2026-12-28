package org.firstinspires.ftc.teamcode.Intake.testClasses;

import static org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM.power;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Intake.IntakeFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM;

@Config
@TeleOp(group = "Intake Transfer", name = "Full Intake Transfer")
public class IntakeTransferTest extends LinearOpMode {


    private NewIntakeTransferHWmap hwmap;
    private GamepadEx gamepad;
    private IntakeFSM intakeFSM;
    private TransferFSM transferFSM;


    /*    private Logger logger;*/

    @Override

    public void runOpMode() throws InterruptedException {

        this.telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        /*       this.logger = logger;*/
        hwmap = new NewIntakeTransferHWmap(hardwareMap);
        gamepad = new GamepadEx(gamepad1);
        /*      logger = new Logger(telemetry);*/
        transferFSM = new TransferFSM(hwmap, telemetry);
        intakeFSM = new IntakeFSM(hwmap, telemetry, transferFSM);

        boolean lastL2 = false;
        boolean beltEnabled = true;

        waitForStart();
        while (opModeIsActive()) {

            telemetry.addData("Current State ", org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM.State);
            telemetry.addData("Power ", power);
            telemetry.addData("Velocity ", hwmap.getTransferMotor().getVelocity());

            telemetry.update();
            gamepad.readButtons();
            boolean l2 = gamepad1.left_trigger > 0.5;
            boolean l2Pressed = l2 && !lastL2;

            if (l2Pressed) {
                if (intakeFSM.isIntaking() || beltEnabled) {
                    intakeFSM.forceStop();
                    beltEnabled = false;
                    GateFSM.targetPosition = GateFSM.positionUp;
                } else {
                    intakeFSM.intake();
                    beltEnabled = true;
                    GateFSM.targetPosition = GateFSM.positionDown;
                }
            }

            if (!beltEnabled) {
                TransferMotorFSM.targetVelocity = 0;
            }

            intakeFSM.updateState(gamepad.wasJustPressed(GamepadKeys.Button.Y), gamepad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT) || l2Pressed);
            transferFSM.updateState(gamepad.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER), gamepad.wasJustPressed(GamepadKeys.Button.DPAD_LEFT) || l2Pressed);

            lastL2 = l2;
        }

    }
}
package org.firstinspires.ftc.teamcode.Launcher.testClasses;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Launcher.FlywheelFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM;

@Config
@TeleOp(group = "Launcher", name = "Flywheel Test")
public class FlywheelTest extends LinearOpMode {

    public static double TARGET_TICKS_PER_SEC = 0;

    public static boolean ENABLE_FLYWHEEL = false;
    public static boolean ENABLE_INTAKE = false;
    public static boolean ENABLE_TRANSFER = false;

    public static double GATE_OPEN_DELAY_SEC = 0.50;

    private static final double MOTOR_REVS_PER_FLYWHEEL_REV = 3.0 / 2.0;

    @Override
    public void runOpMode() throws InterruptedException {

        ENABLE_FLYWHEEL = false;
        ENABLE_INTAKE = false;
        ENABLE_TRANSFER = false;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);
        HWMap hwMap = new HWMap(hardwareMap);
        NewIntakeTransferHWmap feedMap = new NewIntakeTransferHWmap(hardwareMap);
        Logger logger = new Logger(telemetry);
        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();
        FlywheelFSM flywheel = new FlywheelFSM(hwMap, logger, voltageSensor);
        double ticksPerRev = hwMap.getFlywheelMotor().getCPR();
        if (!Double.isFinite(ticksPerRev) || ticksPerRev <= 0) {
            telemetry.addLine("Invalid encoder CPR");
            telemetry.update();
            return;
        }
        TransferMotorFSM transfer = new TransferMotorFSM(feedMap, telemetry);
        transfer.stop();
        DcMotorEx intake = feedMap.getIntakeMotor().motorEx;
        double feedTicksPerSec = 700.0 * feedMap.getIntakeMotor().getCPR() / 60.0;
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feedMap.getIntakeMotor().motor.setDirection(DcMotorSimple.Direction.REVERSE);
        feedMap.getIntakeMotor().stopMotor();
        feedMap.getTransferMotor().stopMotor();
        GateFSM gate = new GateFSM(feedMap, telemetry);
        gate.MoveDown();
        gate.updateState();
        ElapsedTime gateOpenTimer = new ElapsedTime();
        boolean wasGateOpen = false;
        boolean intakeStopped = false;
        boolean restartPending = false;
        boolean slowFeed = false;
        boolean velocityMode = false;
        try {
            waitForStart();
            while (opModeIsActive()) {
                double requestedTPS = TARGET_TICKS_PER_SEC;
                double targetTPS = ENABLE_FLYWHEEL && Double.isFinite(requestedTPS) && requestedTPS > 0 ? requestedTPS : 0;
                double targetRPM = (targetTPS * 60.0) / (ticksPerRev * MOTOR_REVS_PER_FLYWHEEL_REV);
                flywheel.setTargetRPM(targetRPM);
                flywheel.updateState();
                double currentTPS = flywheel.getCurrentRPM()
                        * MOTOR_REVS_PER_FLYWHEEL_REV
                        * ticksPerRev / 60.0;
                double errorTPS = targetTPS - currentTPS;
                boolean shooting = gamepad1.right_trigger > 0.5;
                if (shooting) {
                    gate.MoveUp();
                } else {
                    gate.MoveDown();
                }
                gate.updateState();
                boolean gateOpen = gate.AT_UP();
                if (gateOpen && !wasGateOpen) {
                    gateOpenTimer.reset();
                    restartPending = true;
                }
                wasGateOpen = gateOpen;
                double gateDelay = GATE_OPEN_DELAY_SEC;
                double gateElapsed = gateOpenTimer.seconds();
                boolean gateReady = gateOpen && Double.isFinite(gateDelay) && gateDelay >= 0 && gateElapsed >= gateDelay;
                if (gateReady && restartPending) {
                    slowFeed = intakeStopped;
                    intakeStopped = false;
                    restartPending = false;
                }
                if (!gateOpen) {
                    slowFeed = false;
                    restartPending = false;
                }
                if (gamepad1.b) {
                    intakeStopped = true;
                }
                boolean feedAllowed = !gateOpen || gateReady;
                boolean runIntake = ENABLE_INTAKE
                        && !intakeStopped
                        && feedAllowed;
                boolean useVelocity = runIntake && slowFeed;
                if (useVelocity != velocityMode) {
                    intake.setPower(0);
                    intake.setMode(useVelocity ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    velocityMode = useVelocity;
                }

                if (useVelocity) {
                    intake.setVelocity(feedTicksPerSec);
                } else {
                    intake.setPower(runIntake ? 1.0 : 0.0);
                }
                if (ENABLE_TRANSFER && feedAllowed) {
                    transfer.move();
                } else {
                    transfer.stop();
                }
                transfer.updateState(gateReady);
                telemetry.addData("Target TPS", targetTPS);
                telemetry.addData("Actual TPS", currentTPS);
                telemetry.addData("Error TPS", errorTPS);

                telemetry.addData("Target Flywheel RPM", targetRPM);
                telemetry.addData("Actual Flywheel RPM",
                        flywheel.getCurrentRPM());

                telemetry.addData("Flywheel RPM Error",
                        flywheel.getRPMError());
                flywheel.log();
                telemetry.update();
                idle();
            }

        } finally {
            flywheel.stop();
            intake.setPower(0);
            transfer.stop();
            gate.MoveDown();
            gate.updateState();
            ENABLE_FLYWHEEL = false;
            ENABLE_INTAKE = false;
            ENABLE_TRANSFER = false;
        }
    }
}
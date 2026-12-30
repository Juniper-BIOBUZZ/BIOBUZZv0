package org.firstinspires.ftc.teamcode.Launcher.testClasses;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.arcrobotics.ftclib.hardware.motors.MotorEx;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM;

@Config
@TeleOp(name = "ffCoefficient", group = "Launcher")
public class ffCoefficient extends LinearOpMode {

    public static double POWER = 0.0;
    public static boolean ENABLE = false;

    public static boolean ENABLE_INTAKE = false;
    public static boolean ENABLE_TRANSFER = false;

    public static double GATE_OPEN_DELAY_SEC = 0.50;

    public static double SETTLE_TIME_SEC = 3.0;
    public static double AVERAGE_TIME_SEC = 2.0;

    private static final double MOTOR_REVS_PER_FLYWHEEL_REV = 3.0 / 2.0;

    @Override
    public void runOpMode() throws InterruptedException {

        ENABLE = false;
        POWER = 0.0;

        ENABLE_INTAKE = false;
        ENABLE_TRANSFER = false;

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.setMsTransmissionInterval(50);

        HWMap hwMap = new HWMap(hardwareMap);

        NewIntakeTransferHWmap feedMap =
                new NewIntakeTransferHWmap(hardwareMap);

        MotorEx motor = hwMap.getFlywheelMotor();

        motor.stopMotor();

        motor.motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        MotorWrapper flywheelMotor = new MotorWrapper(
                motor, false, 1, false
        );

        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();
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

        ElapsedTime settleTimer = new ElapsedTime();
        ElapsedTime averageTimer = new ElapsedTime();
        ElapsedTime noMotionTimer = new ElapsedTime();

        double lastPower = 0;

        double rpmSum = 0;
        double voltageSum = 0;

        double averageRPM = 0;
        double averageVoltage = 0;
        double coefficient = 0;

        int samples = 0;

        boolean averaging = false;
        boolean resultReady = false;
        boolean fault = false;

        try {
            waitForStart();
            while (opModeIsActive()) {
                double request = POWER;
                double power = ENABLE && Double.isFinite(request)
                        ? Range.clip(request, 0.0, 1.0)
                        : 0.0;

                if (power != lastPower) {
                    settleTimer.reset();
                    averageTimer.reset();
                    if (lastPower == 0) {
                        noMotionTimer.reset();
                    }

                    rpmSum = 0;
                    voltageSum = 0;
                    samples = 0;

                    averageRPM = 0;
                    averageVoltage = 0;
                    coefficient = 0;

                    averaging = false;
                    resultReady = false;

                    lastPower = power;
                }

                flywheelMotor.readVelocity();
                double motorRPM = flywheelMotor.getRPM();
                double flywheelRPM =
                        motorRPM / MOTOR_REVS_PER_FLYWHEEL_REV;
                double voltage = voltageSensor.getVoltage();
                if (power == 0) {
                    fault = false;
                    noMotionTimer.reset();
                } else if (!Double.isFinite(flywheelRPM)
                        || flywheelRPM < -50) {
                    fault = true;
                } else if (flywheelRPM >= 50) {
                    noMotionTimer.reset();
                } else if (noMotionTimer.seconds() >= 1.0) {
                    fault = true;
                }
                double commandedPower = fault ? 0.0 : power;
                motor.motor.setPower(commandedPower);
                double appliedVoltage = commandedPower * voltage;
                if (flywheelRPM > 100
                        && Double.isFinite(voltage)
                        && voltage > 0) {
                }
                if (!fault && power > 0
                        && settleTimer.seconds() >= SETTLE_TIME_SEC) {
                    if (!averaging) {
                        averaging = true;
                        averageTimer.reset();
                    }

                    if (flywheelRPM > 100
                            && Double.isFinite(voltage)
                            && voltage > 0) {

                        rpmSum += flywheelRPM;
                        voltageSum += voltage;
                        samples++;
                    }

                    if (averageTimer.seconds()
                            >= Math.max(0.1, AVERAGE_TIME_SEC)
                            && samples > 0) {
                        averageRPM = rpmSum / samples;
                        averageVoltage = voltageSum / samples;
                        rpmSum = 0;
                        voltageSum = 0;
                        samples = 0;
                        averageTimer.reset();
                    }
                }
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
                boolean gateReady = gateOpen
                        && Double.isFinite(gateDelay)
                        && gateDelay >= 0
                        && gateElapsed >= gateDelay;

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
                telemetry.addData("Power", commandedPower);
                telemetry.addData("Applied Voltage", appliedVoltage);

                telemetry.addData("Motor RPM", motorRPM);
                telemetry.addData("Flywheel RPM", flywheelRPM);

                telemetry.addData("Average RPM", averageRPM);
                telemetry.addData("Average Voltage", averageVoltage);

                telemetry.addData("Intake",
                        !runIntake ? "Stopped"
                                : useVelocity ? "700 RPM"
                                : "Full power");

                telemetry.update();

                idle();
            }
        } finally {
            motor.stopMotor();
            intake.setPower(0);
            transfer.stop();
            gate.MoveDown();
            gate.updateState();

            POWER = 0.0;
            ENABLE = false;

            ENABLE_INTAKE = false;
            ENABLE_TRANSFER = false;
        }
    }
}
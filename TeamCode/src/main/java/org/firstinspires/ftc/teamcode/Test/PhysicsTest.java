package org.firstinspires.ftc.teamcode.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM;
import org.firstinspires.ftc.teamcode.Core.MechanumHardwareMap;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Core.Physics;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Core.Pinpoint;
import org.firstinspires.ftc.teamcode.Core.RobotSettings;
import org.firstinspires.ftc.teamcode.Launcher.FlywheelFSM;
import org.firstinspires.ftc.teamcode.Launcher.PositionFSM;
import org.firstinspires.ftc.teamcode.Launcher.TurretFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;

@Config
@TeleOp(name = "PhysicsTest", group = "Launcher")
public class PhysicsTest extends LinearOpMode {
    public static boolean ENABLE_FLYWHEEL = false;
    public static boolean ENABLE_INTAKE = false;
    public static boolean ENABLE_TRANSFER = false;
    public static boolean USE_PHYSICS = true;
    public static volatile boolean LOG_CSV = false;
    public static double GATE_OPEN_DELAY_SEC = 0.50;
    public static double ENTRY_ANGLE_DEG = -60.0;
    public static double TURRET_ANGLE_DEG = 0.0;
    public static double MANUAL_RPM = 6000;
    public static double MANUAL_HOOD = 0.0;

    private static Object reading(double value) {
        return Double.isFinite(value) ? Double.valueOf(value) : "--";
    }

    @Override
    public void runOpMode() throws InterruptedException {
        LOG_CSV = false;
        ENABLE_FLYWHEEL = false;
        ENABLE_INTAKE = false;
        ENABLE_TRANSFER = false;

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);
        Logger logger = new Logger(telemetry);
        HWMap hwMap = new HWMap(hardwareMap);
        NewIntakeTransferHWmap feedMap = new NewIntakeTransferHWmap(hardwareMap);
        MechanumHardwareMap driveMap = new MechanumHardwareMap(hardwareMap);
        RobotSettings settings = RobotSettings.load();
        Pinpoint pinpoint = new Pinpoint(driveMap);
        pinpoint.setPosition(settings.startPosState.getPose2D());
        RobotSettings.Cell cell = settings.alliance.startUpCell();
        double cpr = hwMap.getFlywheelMotor().getCPR();
        java.util.Iterator<com.qualcomm.robotcore.hardware.VoltageSensor> sensors =
                hardwareMap.voltageSensor.iterator();
        FlywheelFSM flywheel = new FlywheelFSM(hwMap, logger, sensors.hasNext() ? sensors.next() : null);
        TurretFSM turret = new TurretFSM(hwMap, logger);
        TransferMotorFSM transfer = new TransferMotorFSM(feedMap, telemetry);
        transfer.stop();

        DcMotorEx intake = feedMap.getIntakeMotor().motorEx;
        double feedTicksPerSec = 700.0 * feedMap.getIntakeMotor().getCPR() / 60.0;
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feedMap.getIntakeMotor().motor.setDirection(DcMotorSimple.Direction.REVERSE);
        feedMap.getIntakeMotor().stopMotor();
        feedMap.getTransferMotor().stopMotor();
        GateFSM gate = new GateFSM(feedMap, telemetry);

        TURRET_ANGLE_DEG = 0.0;
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        PhysicsCsv csv = new PhysicsCsv();
        ElapsedTime gateOpenTimer = new ElapsedTime();
        boolean wasGateOpen = false;
        boolean intakeStopped = false;
        boolean restartPending = false;
        boolean slowFeed = false;
        boolean velocityMode = false;

        try {
            while (opModeIsActive()) {
                double requestedAngle = TURRET_ANGLE_DEG;
                if (Double.isFinite(requestedAngle)) turret.setTargetAngle(requestedAngle);
                turret.updateState();
                double turretDeg = turret.getCurrentAngle() - PositionFSM.TURRET_TRIM;
                pinpoint.update();
                double distanceIn = Double.NaN;
                double x = Double.NaN, y = Double.NaN, heading = Double.NaN;
                double goalX = Double.NaN, goalY = Double.NaN;
                double offsetX = PositionFSM.TURRET_X, offsetY = PositionFSM.TURRET_Y;
                if (pinpoint.positionSet() && pinpoint.isPoseValid()) {
                    x = pinpoint.getX();
                    y = pinpoint.getY();
                    heading = pinpoint.getHeading();
                    double margin = Math.max(0, PositionFSM.CELL_SWITCH_MARGIN_IN);
                    if (x < -margin) cell = RobotSettings.Cell.AUDIENCE_SIDE;
                    else if (x > margin) cell = RobotSettings.Cell.FAR_SIDE;
                    Pose2D goal = settings.alliance.getCell(cell);
                    goalX = goal.getX(DistanceUnit.INCH);
                    goalY = goal.getY(DistanceUnit.INCH);
                    distanceIn = Physics.distanceToGoal(x, y, heading, offsetX, offsetY, goalX, goalY);
                }

                double hood = MANUAL_HOOD;
                double rpm = MANUAL_RPM;
                boolean automatic = USE_PHYSICS;
                double entry = ENTRY_ANGLE_DEG;
                long sampleNs = System.nanoTime();
                Physics.Solution result = null;
                if (automatic) {
                    rpm = Double.NaN;
                    hood = Double.NaN;
                    if (Double.isFinite(distanceIn)) {
                        result = Physics.solveUndershooterFromPose(x, y, heading, offsetX, offsetY,
                                goalX, goalY, turretDeg, entry, cpr);
                        rpm = result.rpm;
                        hood = result.hood;
                    }
                }
                flywheel.setTargetRPM(ENABLE_FLYWHEEL ? Physics.limitRPM(rpm) : 0);
                boolean shooting = gamepad1.right_trigger > 0.5;
                if (shooting) gate.MoveUp();
                else gate.MoveDown();
                gate.updateState();
                boolean gateOpen = gate.AT_UP();
                flywheel.updateState();

                boolean pitchValid = Double.isFinite(hood) && hood >= 0 && hood <= 1;
                if (pitchValid) {
                    hwMap.getPitchServo().setPosition(hood);
                }

                if (gateOpen && !wasGateOpen) {
                    gateOpenTimer.reset();
                    restartPending = true;
                }
                wasGateOpen = gateOpen;
                double gateDelay = GATE_OPEN_DELAY_SEC;
                double gateElapsed = gateOpenTimer.seconds();
                boolean gateReady = gateOpen && Double.isFinite(gateDelay)
                        && gateDelay >= 0 && gateElapsed >= gateDelay;

                if (gateReady && restartPending) {
                    slowFeed = intakeStopped;
                    intakeStopped = false;
                    restartPending = false;
                }
                if (!gateOpen) {
                    slowFeed = false;
                    restartPending = false;
                }
                if (gamepad1.b) intakeStopped = true;

                boolean feedAllowed = !gateOpen || gateReady;
                boolean runIntake = ENABLE_INTAKE && !intakeStopped && feedAllowed;
                boolean useVelocity = runIntake && slowFeed;
                if (useVelocity != velocityMode) {
                    intake.setPower(0);
                    intake.setMode(useVelocity ? DcMotor.RunMode.RUN_USING_ENCODER
                            : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    velocityMode = useVelocity;
                }
                if (useVelocity) intake.setVelocity(feedTicksPerSec);
                else intake.setPower(runIntake ? 1.0 : 0.0);

                if (ENABLE_TRANSFER && feedAllowed) {
                    transfer.move();
                } else {
                    transfer.stop();
                }
                transfer.updateState(gateReady);

                Physics.Shot shot = result == null ? null : result.shot;
                String mode = !automatic ? "MANUAL" : result == null ? "NO VALID POSE"
                        : shot == null ? "NO SOLUTION" : !Double.isFinite(rpm) ? "INVALID FLYWHEEL TARGET"
                        : shot.angleLimited ? "HOOD LIMIT" : "TRACKING";
                csv.update(sampleNs, automatic, mode, x, y, heading, offsetX, offsetY,
                        goalX, goalY, distanceIn, entry, cpr, turretDeg, result);
                logger.log("Physics CSV", csv.status, Logger.LogLevels.PRODUCTION);
                logger.log("Shot mode", mode, Logger.LogLevels.PRODUCTION);
                logger.log("Goal distance (in)", reading(distanceIn), Logger.LogLevels.PRODUCTION);
                logger.log("Shot range (in)", reading(result == null ? Double.NaN : result.rangeIn),
                        Logger.LogLevels.PRODUCTION);
                telemetry.addData("Exit offset (in)", reading(Physics.exitOffsetForServo(hood)));
                telemetry.addData("Hood command", reading(hood));
                telemetry.addData("Pitch encoder (V)", hwMap.getPitchEncoder().getVoltage());
                telemetry.addData("Pitch status", !pitchValid ? "HOLDING LAST COMMAND"
                        : !automatic ? "MANUAL" : shot.angleLimited ? "HOOD LIMIT" : "TRACKING");
                telemetry.addData("Launch requested (deg)", reading(shot == null ? Double.NaN : shot.requestedAngleDeg));
                telemetry.addData("Launch commanded (deg)", reading(Physics.launchAngleForServo(hood)));
                logger.log("Entry requested (deg)", reading(entry), Logger.LogLevels.PRODUCTION);
                logger.log("Entry predicted (deg)", reading(shot == null ? Double.NaN : shot.entryAngleDeg),
                        Logger.LogLevels.PRODUCTION);
                telemetry.addData("Ball speed (in/s)", reading(shot == null ? Double.NaN : shot.ballSpeedInPerSec));
                telemetry.addData("Target TPS", flywheel.getTargetRPM() * cpr * Physics.MOTOR_REVS_PER_FLYWHEEL_REV / 60.0);
                telemetry.addData("Actual TPS", flywheel.getCurrentRPM() * cpr * Physics.MOTOR_REVS_PER_FLYWHEEL_REV / 60.0);
                telemetry.addData("TPS fit", !automatic ? "MANUAL" : !Double.isFinite(cpr) || cpr <= 0
                        ? "INVALID CPR" : shot == null ? "NO SOLUTION"
                        : result.extrapolated ? "EXTRAPOLATED" : "IN RANGE");
                logger.print();
                idle();
            }
        } finally {
            LOG_CSV = false;
            try {
                stopMechanisms(flywheel, transfer, hwMap, feedMap, gate);
            } finally {
                csv.close();
            }
        }
    }

    private void stopMechanisms(FlywheelFSM flywheel, TransferMotorFSM transfer,
                                HWMap hwMap, NewIntakeTransferHWmap feedMap, GateFSM gate) {
        ENABLE_FLYWHEEL = false;
        ENABLE_INTAKE = false;
        ENABLE_TRANSFER = false;
        transfer.stop();
        flywheel.stop();
        hwMap.getTurretMotor().stopMotor();
        feedMap.getIntakeMotor().stopMotor();
        feedMap.getTransferMotor().stopMotor();
        gate.MoveDown();
        gate.updateState();
    }

    private static final class PhysicsCsv {
        private static final String HEADER =
                "elapsed_ms,status,robot_x_in,robot_y_in,heading_deg,turret_offset_x_in,turret_offset_y_in,"
                        + "goal_x_in,goal_y_in,distance_in,entry_requested_deg,pass_through_height_offset_in,"
                        + "goal_height_in,gravity_in_s2,tps_a,tps_b,tps_c,rpm_multiplier,motor_cpr,motor_revs_per_flywheel_rev,max_rpm,"
                        + "launch_at_servo_0_deg,launch_at_servo_1_deg,exit_at_servo_0_mm,exit_at_servo_1_mm,"
                        + "turret_relative_deg,exit_offset_0_mm,exit_offset_1_mm,exit_offset_in,"
                        + "range_in,exit_height_in,launch_requested_deg,launch_deg,hood_servo,"
                        + "hood_limited,ball_speed_in_s,flight_time_s,entry_predicted_deg,target_motor_tps,flywheel_rpm";
        private BufferedWriter writer;
        private String status = "OFF";
        private String path;
        private final long session = System.currentTimeMillis();
        private int sequence;
        private long startNs, flushNs;
        private final StringBuilder row = new StringBuilder(512);

        void update(long now, boolean automatic, String mode, double x, double y, double heading,
                    double offsetX, double offsetY, double goalX, double goalY, double distance,
                    double entry, double cpr, double turretDeg, Physics.Solution result) {
            if (!LOG_CSV || !automatic) {
                close();
                if (LOG_CSV && !automatic) status = "Waiting for USE_PHYSICS";
                else if (!LOG_CSV && status.startsWith("Waiting")) status = "OFF";
                return;
            }
            try {
                if (writer == null) {
                    File dir = new File("/sdcard/FIRST");
                    if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("Cannot create " + dir);
                    File file;
                    do {
                        String index = String.format(java.util.Locale.US, "%04d", ++sequence);
                        file = new File(dir, "physics_" + session + "_" + index + ".csv");
                    } while (!file.createNewFile());
                    path = file.getAbsolutePath();
                    writer = new BufferedWriter(new FileWriter(file), 32768);
                    writer.write(HEADER);
                    writer.newLine();
                    startNs = flushNs = now;
                    status = "Logging " + path;
                }

                Physics.Shot shot = result == null ? null : result.shot;
                row.setLength(0);
                row.append((now - startNs) / 1e6).append(',').append(mode);
                numbers(x, y, heading, offsetX, offsetY, goalX, goalY, distance, entry,
                        Physics.PASS_THROUGH_HEIGHT_OFFSET_IN,
                        Physics.GOAL_HEIGHT_IN, Physics.GRAVITY,
                        Physics.TPS_A, Physics.TPS_B, Physics.TPS_C, Physics.RPM_MULTIPLIER,
                        cpr, Physics.MOTOR_REVS_PER_FLYWHEEL_REV,
                        Physics.MAX_RPM, Physics.LAUNCH_AT_SERVO_ZERO_DEG,
                        Physics.LAUNCH_AT_SERVO_ONE_DEG, Physics.EXIT_HEIGHT_AT_SERVO_ZERO_MM,
                        Physics.EXIT_HEIGHT_AT_SERVO_ONE_MM);
                numbers(turretDeg, Physics.EXIT_OFFSET_AT_SERVO_ZERO_MM, Physics.EXIT_OFFSET_AT_SERVO_ONE_MM,
                        shot == null ? Double.NaN : Physics.exitOffsetForServo(result.hood));
                boolean hasRange = result != null && Double.isFinite(result.rangeIn);
                numbers(hasRange ? result.rangeIn : Double.NaN);
                if (shot == null) {
                    row.append(",,,,,,,,,,");
                } else {
                    numbers(Physics.exitHeightForServo(result.hood), shot.requestedAngleDeg,
                            shot.angleDeg, result.hood);
                    row.append(',').append(shot.angleLimited);
                    numbers(shot.ballSpeedInPerSec, shot.flightTimeSec, shot.entryAngleDeg, result.targetTPS, result.rpm);
                }
                writer.write(row.toString());
                writer.newLine();
                if (now - flushNs >= 1_000_000_000L) {
                    writer.flush();
                    flushNs = now;
                }
            } catch (IOException | SecurityException e) {
                LOG_CSV = false;
                close();
                status = "CSV error - " + e.getMessage();
            }
        }

        private void numbers(double... values) {
            for (double value : values) {
                row.append(',');
                if (Double.isFinite(value)) row.append(value);
            }
        }

        void close() {
            if (writer == null) return;
            try {
                writer.close();
                status = "Saved " + path;
            } catch (IOException | SecurityException e) {
                LOG_CSV = false;
                status = "CSV close error - " + e.getMessage();
            } finally {
                writer = null;
            }
        }
    }
}

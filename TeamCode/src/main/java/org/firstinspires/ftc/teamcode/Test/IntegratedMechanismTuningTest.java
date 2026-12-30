package org.firstinspires.ftc.teamcode.Test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.NewIntakeTransferHWmap;
import org.firstinspires.ftc.teamcode.Launcher.FlywheelFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferMotorFSM;
import org.firstinspires.ftc.teamcode.Launcher.TurretFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

@Config
@TeleOp(group = "Launcher", name = "Interpolation Test")
public class IntegratedMechanismTuningTest extends LinearOpMode {

    public static boolean ARM = false;
    public static boolean ENABLE_TURRET = false;
    public static boolean ENABLE_PITCH = false;
    public static boolean ENABLE_FLYWHEEL = false;
    public static boolean ENABLE_INTAKE = false;
    public static boolean ENABLE_TRANSFER = false;
    public static boolean ENABLE_GATE = false;

    public static double TURRET_TARGET_DEG = -4;

    public static double PITCH_TARGET_POSITION = 0.0;
    public static double PITCH_MIN_POSITION = 0.0;
    public static double PITCH_MAX_POSITION = 1.0;

    public static double FLYWHEEL_TARGET_RPM = 0;
    public static double MAX_FLYWHEEL_RPM = 4000;
    public static double GATE_OPEN_DELAY_SEC = 0.50;
    public static double GATE_PULSE_MS = 150;

    // Enter the measured distance in Dashboard. Points last for this OpMode run.
    public static boolean SAVE_POINT = false;
    public static boolean USE_INTERPOLATION = false;
    public static final double INTAKE_RATED_RPM = 1150;

    public static boolean LOG_CSV = false;
    public static double LOG_INTERVAL_MS = 50;
    public static double DISTANCE_IN = 0;
    public static int TRIAL = 1;

    private BufferedWriter csvWriter;
    private String csvStatus = "OFF";
    private double lastLogMs = 0;
    private double lastFlushMs = 0;

    private static final class Point {
        final double rpm, hood;

        Point(double rpm, double hood) {
            this.rpm = rpm;
            this.hood = hood;
        }
    }

    private final TreeMap<Double, Point> points = new TreeMap<>();

    private Point interpolate(double distance) {
        if (points.size() < 2 || !Double.isFinite(distance)) return null;
        Map.Entry<Double, Point> a = points.floorEntry(distance);
        Map.Entry<Double, Point> b = points.ceilingEntry(distance);
        // Do not extrapolate beyond the measured distances.
        if (a == null || b == null) return null;
        if (a.getKey().equals(b.getKey())) return a.getValue();
        double t = (distance - a.getKey()) / (b.getKey() - a.getKey());
        Point start = a.getValue(), end = b.getValue();
        return new Point(start.rpm + t * (end.rpm - start.rpm),
                start.hood + t * (end.hood - start.hood));
    }

    @Override
    public void runOpMode() throws InterruptedException {

        ARM = false;
        ENABLE_TURRET = false;
        ENABLE_PITCH = false;
        ENABLE_FLYWHEEL = false;
        ENABLE_INTAKE = false;
        ENABLE_TRANSFER = false;
        ENABLE_GATE = false;
        LOG_CSV = false;
        SAVE_POINT = false;
        USE_INTERPOLATION = false;
        points.clear();

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        Logger logger = new Logger(telemetry);
        HWMap hwMap = new HWMap(hardwareMap);

        TurretFSM turret = new TurretFSM(hwMap, logger);
        FlywheelFSM flywheel = new FlywheelFSM(hwMap, logger);

        NewIntakeTransferHWmap feedMap = new NewIntakeTransferHWmap(hardwareMap);
        TransferMotorFSM transfer = new TransferMotorFSM(feedMap, telemetry);
        transfer.stop();
        DcMotorEx intake = feedMap.getIntakeMotor().motorEx;
        double intakeCPR = feedMap.getIntakeMotor().getCPR();
        feedMap.getIntakeMotor().stopMotor();
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.stop();

        // GateFSM commands down in its constructor. Set both endpoints first.
        double previousUp = GateFSM.positionUp;
        double previousDown = GateFSM.positionDown;
        GateFSM.positionUp = 0.4;
        GateFSM.positionDown = 0.0;
        GateFSM gate = new GateFSM(feedMap, telemetry);

        try {
            while (opModeInInit()) {
                telemetry.addLine("Use ARM and individual enables in Dashboard.");
                telemetry.addLine("Hood 0 = highest, 1 = lowest. Enter distance in inches.");
                telemetry.addLine("Right trigger holds gate up. B stops intake.");
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;
            ElapsedTime runtime = new ElapsedTime();
            ElapsedTime gateTimer = new ElapsedTime();
            boolean wasOpen = false, lastR1 = false, pending = false;
            boolean intakeStopped = false, slowFeed = false, velocityMode = false;
            double pulseEnd = -1;
            String pointStatus = "No points recorded";

            while (opModeIsActive()) {
                double timeMs = runtime.milliseconds();
                double distance = DISTANCE_IN;
                boolean armed = ARM;
                boolean automatic = USE_INTERPOLATION;
                double min = safeClip(PITCH_MIN_POSITION, 0, 1, 0);
                double max = safeClip(PITCH_MAX_POSITION, min, 1, min);
                double rpmLimit = Double.isFinite(MAX_FLYWHEEL_RPM) ? Math.max(0, MAX_FLYWHEEL_RPM) : 0;
                double manualRpm = FLYWHEEL_TARGET_RPM, manualHood = PITCH_TARGET_POSITION;
                if (SAVE_POINT) {
                    SAVE_POINT = false;
                    if (!automatic && Double.isFinite(distance) && distance > 0
                            && manualRpm > 0 && manualRpm <= rpmLimit
                            && manualHood >= min && manualHood <= max) {
                        points.put(distance, new Point(manualRpm, manualHood));
                        pointStatus = "Saved " + distance + " in";
                    } else {
                        pointStatus = "Use manual mode with valid distance, RPM and hood";
                    }
                }
                Point point = automatic ? interpolate(distance) : null;
                boolean valid = !automatic || (point != null && point.rpm <= rpmLimit
                        && point.hood >= min && point.hood <= max);
                boolean turretOn = armed && ENABLE_TURRET;
                boolean pitchOn = armed && ENABLE_PITCH && valid;
                boolean flywheelOn = armed && ENABLE_FLYWHEEL && valid;
                boolean intakeOn = armed && ENABLE_INTAKE;
                boolean transferOn = armed && ENABLE_TRANSFER && valid;
                boolean gateEnabled = armed && ENABLE_GATE && valid;
                if (turretOn) {
                    turret.setTargetAngle(safeClip(TURRET_TARGET_DEG, TurretFSM.minTarget(),
                            TurretFSM.maxTarget(), TurretFSM.maxTarget()));
                }
                turret.updateState(turretOn);

                double flywheelTarget = flywheelOn
                        ? safeClip(automatic ? point.rpm : manualRpm, 0, rpmLimit, 0) : 0;
                flywheel.setTargetRPM(flywheelTarget);
                flywheel.updateState();
                double flywheelActual = flywheel.getCurrentRPM();

                // The hood setpoint depends only on the tuning point or manual input.
                double pitchTarget = pitchOn
                        ? safeClip(automatic ? point.hood : manualHood, min, max, min) : min;
                hwMap.getPitchServo().setPosition(pitchTarget);
                double pitchCommand = hwMap.getPitchServo().getPosition();

                boolean r1 = gamepad1.right_bumper;
                if (!gateEnabled) pulseEnd = -1;
                else if (r1 && !lastR1 && Double.isFinite(GATE_PULSE_MS)) {
                    pulseEnd = timeMs + Math.max(0, GATE_PULSE_MS);
                }
                lastR1 = r1;
                boolean gateRequested = gateEnabled && (gamepad1.right_trigger > 0.5 || timeMs < pulseEnd);
                if (gateRequested) gate.MoveUp();
                else gate.MoveDown();
                gate.updateState();
                boolean gateOn = gate.AT_UP();
                double gateCommand = GateFSM.targetPosition;
                if (gateOn && !wasOpen) {
                    gateTimer.reset();
                    pending = true;
                }
                wasOpen = gateOn;
                double delay = GATE_OPEN_DELAY_SEC;
                boolean ready = gateOn && Double.isFinite(delay) && delay >= 0
                        && gateTimer.seconds() >= delay;
                if (!gateOn) {
                    pending = false;
                    slowFeed = false;
                }
                if (!armed) intakeStopped = false;
                if (ready && pending) {
                    slowFeed = intakeStopped;
                    intakeStopped = false;
                    pending = false;
                }
                if (armed && gamepad1.b) intakeStopped = true;

                boolean feedAllowed = !gateOn || ready;
                boolean runIntake = intakeOn && !intakeStopped && feedAllowed;
                boolean useVelocity = runIntake && slowFeed;
                if (velocityMode != useVelocity) {
                    intake.setPower(0);
                    intake.setMode(useVelocity ? DcMotor.RunMode.RUN_USING_ENCODER
                            : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    velocityMode = useVelocity;
                }
                double intakeTarget = runIntake ? (slowFeed ? 700.0 : INTAKE_RATED_RPM) : 0;
                if (useVelocity) intake.setVelocity(intakeTarget * intakeCPR / 60.0);
                else intake.setPower(runIntake ? 1.0 : 0.0);

                // As in PhysicsTest, transfer runs during collection independently of wheel speed.
                if (transferOn && feedAllowed) {
                    transfer.move();
                } else {
                    transfer.stop();
                }
                transfer.updateState(ready);
                double transferTarget = TransferMotorFSM.targetVelocity;

                double turretTarget = turret.getTargetAngle();
                double turretActual = turret.getCurrentAngle();
                double intakeActual = intake.getVelocity() * 60.0 / intakeCPR;
                double transferActual = transfer.currentVelocity;
                double turretAmps = hwMap.getTurretMotor().motorEx.getCurrent(CurrentUnit.AMPS);
                double flywheelAmps = hwMap.getFlywheelMotor().motorEx.getCurrent(CurrentUnit.AMPS);
                double intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
                double transferAmps = transfer.getCurrent();

                telemetry.addData("ARM", armed);
                telemetry.addData("Mode", !automatic ? "MANUAL" : valid ? "INTERPOLATED"
                        : "NO MATCH - check points, distance and limits");
                telemetry.addData("Distance (in) / trial", "%.2f / %d", distance, TRIAL);
                telemetry.addData("Points", points.size() + " / " + pointStatus);
                telemetry.addData("Hood command", pitchCommand);
                telemetry.addData("Flywheel target RPM", flywheelTarget);
                telemetry.addData("Flywheel actual RPM", flywheelActual);
                telemetry.addData("Flywheel error RPM", flywheelTarget - flywheelActual);
                telemetry.addData("Flywheel power", flywheel.getMotorPower());
                telemetry.addData("Flywheel fault", flywheel.getFault());
                telemetry.addData("Turret target / actual", "%.1f / %.1f", turretTarget, turretActual);
                telemetry.addData("Turret fault", turret.FAULTED() ? turret.getFaultReason() : "none");
                telemetry.addData("Gate position", gateCommand);
                telemetry.addData("Gate delay", gateOn && !ready);
                telemetry.addData("Intake stopped manually", intakeStopped);
                telemetry.addData("Intake target / actual RPM", "%.0f / %.0f", intakeTarget, intakeActual);
                telemetry.addData("Transfer target RPM", transferTarget);
                telemetry.addData("Current A (turret / wheel / intake / transfer)",
                        "%.2f / %.2f / %.2f / %.2f", turretAmps, flywheelAmps, intakeAmps, transferAmps);
                telemetry.addData("CSV", csvStatus);
                updateCsv(timeMs, distance, turretOn, pitchOn, flywheelOn, intakeOn, transferOn, gateOn,
                        turretTarget, turretActual, pitchTarget, pitchCommand, flywheelTarget, flywheelActual,
                        intakeTarget, intakeActual, transferTarget, transferActual, gateCommand,
                        turretAmps, flywheelAmps, intakeAmps, transferAmps);
                telemetry.update();
                idle();
            }
        } finally {
            ARM = false;
            gate.MoveDown();
            gate.updateState();
            GateFSM.positionUp = previousUp;
            GateFSM.positionDown = previousDown;
            GateFSM.targetPosition = previousDown;
            transfer.stop();
            flywheel.stop();
            feedMap.getIntakeMotor().stopMotor();
            feedMap.getTransferMotor().stopMotor();
            hwMap.getTurretMotor().stopMotor();
            hwMap.getPitchServo().setPosition(safeClip(PITCH_MIN_POSITION, 0, 1, 0));
            closeCsv();
        }
    }

    private void updateCsv(
            double timeMs, double distance,
            boolean turretOn,
            boolean pitchOn,
            boolean flywheelOn,
            boolean intakeOn,
            boolean transferOn,
            boolean gateOn,
            double turretTarget,
            double turretActual,
            double pitchTarget,
            double pitchCommand,
            double flywheelTarget,
            double flywheelActual,
            double intakeTarget,
            double intakeActual,
            double transferTarget,
            double transferActual,
            double gateCommand,
            double turretAmps,
            double flywheelAmps,
            double intakeAmps,
            double transferAmps
    ) {

        if (!LOG_CSV) {
            if (csvWriter != null) {
                closeCsv();
            } else {
                csvStatus = "OFF";
            }
            return;
        }

        if (csvWriter == null) {

            File folder = new File("/sdcard/FIRST");

            if (!folder.exists() && !folder.mkdirs()) {
                csvStatus = "ERROR: cannot create /sdcard/FIRST";
                LOG_CSV = false;
                return;
            }

            String stamp = new SimpleDateFormat(
                    "yyyyMMdd_HHmmss",
                    Locale.US
            ).format(new Date());

            File file = new File(
                    folder,
                    "integrated_tuning_" + stamp + ".csv"
            );

            try {

                csvWriter = new BufferedWriter(new FileWriter(file));

                csvWriter.write(
                        "time_ms,trial,distance_in,turret_on,turret_target_deg,turret_actual_deg,"
                                + "pitch_on,pitch_target_position,pitch_command_position,"
                                + "flywheel_on,flywheel_target_rpm,flywheel_actual_rpm,"
                                + "intake_on,intake_target_rpm,intake_actual_rpm,"
                                + "transfer_on,transfer_target_rpm,transfer_actual_rpm,"
                                + "gate_on,gate_commanded_position,"
                                + "turret_amps,flywheel_amps,intake_amps,transfer_amps\n"
                );

                csvStatus = file.getAbsolutePath();
                lastLogMs = timeMs - LOG_INTERVAL_MS;
                lastFlushMs = timeMs;

            } catch (IOException e) {

                csvStatus = "ERROR opening CSV: " + e.getMessage();
                closeCsv();
                LOG_CSV = false;
                return;
            }
        }

        if (timeMs - lastLogMs < Math.max(20, LOG_INTERVAL_MS)) {
            return;
        }

        try {

            csvWriter.write(
                    String.format(
                            Locale.US,
                            "%.0f,%d,%.2f,%b,%.2f,%.2f,%b,%.3f,%.3f,"
                                    + "%b,%.1f,%.1f,%b,%.1f,%.1f,%b,%.1f,%.1f,"
                                    + "%b,%.3f,%.3f,%.3f,%.3f,%.3f%n",
                            timeMs,
                            TRIAL,
                            distance,
                            turretOn,
                            turretTarget,
                            turretActual,
                            pitchOn,
                            pitchTarget,
                            pitchCommand,
                            flywheelOn,
                            flywheelTarget,
                            flywheelActual,
                            intakeOn,
                            intakeTarget,
                            intakeActual,
                            transferOn,
                            transferTarget,
                            transferActual,
                            gateOn,
                            gateCommand,
                            turretAmps,
                            flywheelAmps,
                            intakeAmps,
                            transferAmps
                    )
            );

            lastLogMs = timeMs;

            if (timeMs - lastFlushMs >= 1000) {
                csvWriter.flush();
                lastFlushMs = timeMs;
            }

        } catch (IOException e) {

            csvStatus = "ERROR writing CSV: " + e.getMessage();
            closeCsv();
            LOG_CSV = false;
        }
    }

    private static double safeClip(
            double value,
            double min,
            double max,
            double fallback
    ) {

        if (!Double.isFinite(value)
                || !Double.isFinite(min)
                || !Double.isFinite(max)) {
            return fallback;
        }

        return Range.clip(value, min, max);
    }

    private void closeCsv() {

        if (csvWriter != null) {

            try {
                csvWriter.flush();
                csvWriter.close();
            } catch (IOException ignored) {
            }

            csvWriter = null;
        }

        if (!csvStatus.startsWith("ERROR")) {
            csvStatus = "OFF";
        }
    }
}

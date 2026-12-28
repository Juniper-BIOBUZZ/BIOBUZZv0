package org.firstinspires.ftc.teamcode.Launcher.testClasses;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.MotorWrapper;

@Config
@TeleOp(group = "Launcher", name = "Turret Hardstop Test")
public class TurretHardstopTest extends LinearOpMode {

    public static boolean ENABLE_MOTOR = false;
    public static double POWER_CAP = 0.15;
    public static boolean INVERT_MOTOR = false;

    public static double gearRatio = 15.0 / 74.0;

    public static double MAX_ANGLE = 180.0;
    public static double MIN_ANGLE = -180.0;

    public static double FAULT_MARGIN = 5;
    public static double SLOW_ZONE = 30;
    public static double MIN_SLOW_POWER = 0.1;
    public static double LOOKAHEAD_S = 0.06;

    public static double CHECK_POWER = 0.10;
    public static int STUCK_LOOPS = 3;

    public static double POWER_SLEW = 4.0;

    private static final double MAX_SLEW_DT = 0.05;

    private MotorWrapper turretMotor;

    private final ElapsedTime loopTimer = new ElapsedTime();

    private double currentPos = 0;
    private double velocity = 0;
    private double predictedPos = 0;

    private double lastPower = 0;
    private double lastTicks = 0;

    private int stuckCount = 0;

    private boolean faulted = false;

    private String faultReason = "none";
    private String limitedBy = "none";

    @Override
    public void runOpMode() throws InterruptedException {

        ENABLE_MOTOR = false;

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        HWMap hwMap = new HWMap(hardwareMap);

        hwMap.getTurretMotor().setInverted(INVERT_MOTOR);

        hwMap.getTurretMotor().setZeroPowerBehavior(
                Motor.ZeroPowerBehavior.BRAKE
        );

        turretMotor = new MotorWrapper(
                hwMap.getTurretMotor(),
                false,
                gearRatio,
                false
        );

        turretMotor.resetEncoder();
        turretMotor.set(0);

        lastTicks = turretMotor.readandGetPosTicks();

        telemetry.addLine("Park turret at physical zero before init");
        telemetry.addLine("Motor off, turn turret by hand");

        telemetry.update();

        waitForStart();

        loopTimer.reset();

        try {

            while (opModeIsActive()) {

                double dt = loopTimer.seconds();

                loopTimer.reset();

                readTurret();
                checkFaults();

                double requested = ENABLE_MOTOR
                        ? -gamepad1.left_stick_x * POWER_CAP
                        : 0;

                double power = applyHardstops(requested, dt);

                turretMotor.set(power);
                lastPower = power;

                telemetry.addData("Fault", faulted ? faultReason : "none");
                telemetry.addData("Motor on", ENABLE_MOTOR);
                telemetry.addData("Status", status());

                telemetry.addData("Angle", currentPos);
                telemetry.addData("Predicted angle", predictedPos);

                telemetry.addData("To positive limit", MAX_ANGLE - currentPos);
                telemetry.addData("To negative limit", currentPos - MIN_ANGLE);
                telemetry.update();

                idle();
            }

        } finally {

            ENABLE_MOTOR = false;
            turretMotor.set(0);
        }
    }

    private void readTurret() {

        turretMotor.readPosition();
        turretMotor.readVelocity();

        currentPos = turretMotor.getScaledPos();

        velocity = turretMotor.getVelocity()
                / turretMotor.getTicksPerRev()
                * 360.0 * gearRatio;

        predictedPos = currentPos + velocity * LOOKAHEAD_S;
    }

    private void checkFaults() {

        if (!Double.isFinite(currentPos)
                || !Double.isFinite(velocity)) {

            fault("invalid encoder reading");
        }

        if (currentPos > MAX_ANGLE + FAULT_MARGIN
                || currentPos < MIN_ANGLE - FAULT_MARGIN) {

            fault(String.format("past limit at %.1f", currentPos));
        }

        double ticks = turretMotor.readandGetPosTicks();

        if (Math.abs(lastPower) >= CHECK_POWER
                && ticks == lastTicks) {

            stuckCount++;

            if (stuckCount >= STUCK_LOOPS) {
                fault("encoder not moving");
            }

        } else {

            stuckCount = 0;
        }

        lastTicks = ticks;
    }

    private double applyHardstops(double requested, double dt) {

        if (faulted || !ENABLE_MOTOR) {

            limitedBy = faulted ? "fault" : "disabled";
            return 0;
        }

        double power = Range.clip(
                requested, -POWER_CAP, POWER_CAP
        );

        limitedBy = "none";

        double step = POWER_SLEW * Math.min(dt, MAX_SLEW_DT);

        double maxMagnitude =
                Math.signum(power) == Math.signum(lastPower)
                        ? Math.abs(lastPower) + step
                        : step;

        if (Math.abs(power) > maxMagnitude) {

            power = Math.signum(power) * maxMagnitude;
            limitedBy = "slew";
        }

        double cap = POWER_CAP;

        if (power > 0) {
            cap = zoneCap(MAX_ANGLE - predictedPos);
        }

        if (power < 0) {
            cap = zoneCap(predictedPos - MIN_ANGLE);
        }

        if (Math.abs(power) > cap) {

            power = Math.signum(power) * cap;
            limitedBy = "slow zone";
        }

        if (power > 0 && (
                predictedPos >= MAX_ANGLE
                        || currentPos >= MAX_ANGLE)) {

            power = 0;
            limitedBy = "positive limit";
        }

        if (power < 0 && (
                predictedPos <= MIN_ANGLE
                        || currentPos <= MIN_ANGLE)) {

            power = 0;
            limitedBy = "negative limit";
        }

        return power;
    }

    private String status() {

        if (faulted) {
            return "Faulted, restart to clear";
        }

        if (currentPos >= MAX_ANGLE) {
            return "At positive limit";
        }

        if (currentPos <= MIN_ANGLE) {
            return "At negative limit";
        }

        if (MAX_ANGLE - currentPos < SLOW_ZONE) {
            return "Slow zone (positive)";
        }

        if (currentPos - MIN_ANGLE < SLOW_ZONE) {
            return "Slow zone (negative)";
        }

        return "OK";
    }

    private double zoneCap(double distToLimit) {

        if (distToLimit <= 0) {
            return 0;
        }

        if (distToLimit >= SLOW_ZONE) {
            return POWER_CAP;
        }

        return MIN_SLOW_POWER
                + (POWER_CAP - MIN_SLOW_POWER)
                * (distToLimit / SLOW_ZONE);
    }

    private void fault(String reason) {

        if (!faulted) {

            faulted = true;
            faultReason = reason;
        }
    }
}
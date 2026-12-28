package org.firstinspires.ftc.teamcode.Launcher.testClasses;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Core.AxonServoModeWrapper;

@Config
@TeleOp(group = "Launcher", name = "Pitch Servo Mode Test")
public class pitchServoModeTest extends LinearOpMode {

    private AxonServoModeWrapper pitchServo;

    public static boolean ENABLE_SERVO = false;

    public static double targetPosition = 0.50;

    public static boolean INVERT_POSITION = false;
    public static boolean INVERT_ENCODER = false;
    public static double ENCODER_OFFSET = 0.0;

    @Override
    public void runOpMode() throws InterruptedException {

        ENABLE_SERVO = false;

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        Servo servo = hardwareMap.get(Servo.class, "PS");

        AnalogInput encoder = hardwareMap.get(
                AnalogInput.class, "PE"
        );

        pitchServo = new AxonServoModeWrapper(
                servo,
                encoder,
                INVERT_POSITION,
                INVERT_ENCODER,
                ENCODER_OFFSET
        );

        waitForStart();

        while (opModeIsActive()) {

            if (ENABLE_SERVO && Double.isFinite(targetPosition)) {

                pitchServo.setPosition(
                        Range.clip(targetPosition, 0.0, 1.0)
                );
            }

            pitchServo.readPos();

            telemetry.addData("Servo Enabled", ENABLE_SERVO);

            telemetry.addData(
                    "Target Position",
                    "%.3f",
                    targetPosition
            );

            telemetry.addData(
                    "Commanded Position",
                    "%.3f",
                    pitchServo.getPosition()
            );

            telemetry.addData(
                    "Encoder Voltage",
                    "%.3f",
                    pitchServo.readAndGetVoltage()
            );

            telemetry.addData(
                    "Encoder Angle",
                    "%.2f",
                    pitchServo.getServoAngle()
            );

            if (servo instanceof PwmControl) {

                telemetry.addData(
                        "PWM Enabled",
                        ((PwmControl) servo).isPwmEnabled()
                );

            } else {

                telemetry.addData("PWM Enabled", "Unavailable");
            }

            telemetry.addData(
                    "Servo Connection",
                    servo.getConnectionInfo()
            );

            telemetry.update();
            idle();
        }

        ENABLE_SERVO = false;
    }
}
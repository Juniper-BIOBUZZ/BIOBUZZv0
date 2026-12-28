package org.firstinspires.ftc.teamcode.Core;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

public class HWMap {

    private GoBildaPinpointDriver odo;

    private final MotorEx flywheelMotor;
    private final MotorEx turretMotor;
    private final Servo pitchServo;
    private final AnalogInput pitchEncoder;
    private final MotorEx intakeMotor;
    private final MotorEx transferMotor;
    private final Servo transferServo;
    private final AnalogInput transferEncoder;
    public DcMotorEx FLM;
    public DcMotorEx FRM;
    public DcMotorEx BRM;
    public DcMotorEx BLM;
    private VoltageSensor voltageSensor;


    public HWMap(HardwareMap hardwareMap) {
        flywheelMotor = new MotorEx(hardwareMap, "FM", Motor.GoBILDA.BARE);
        flywheelMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        turretMotor = new MotorEx(hardwareMap, "TM", Motor.GoBILDA.RPM_1150);
        pitchServo = hardwareMap.get(Servo.class, "PS");
        pitchEncoder = hardwareMap.get(AnalogInput.class, "PE");
        transferEncoder = hardwareMap.get(AnalogInput.class, "TE");

        intakeMotor = new MotorEx(hardwareMap, "IM", Motor.GoBILDA.RPM_1150);
        transferServo = hardwareMap.get(Servo.class, "TS");
        transferMotor = new MotorEx(hardwareMap, "TRM", Motor.GoBILDA.RPM_312);


        FLM = hardwareMap.get(DcMotorEx.class, "FLM");
        FRM = hardwareMap.get(DcMotorEx.class, "FRM");
        BLM = hardwareMap.get(DcMotorEx.class, "BLM");
        BRM = hardwareMap.get(DcMotorEx.class, "BRM");


        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
    }

    public MotorEx getTransferMotor() {
        return transferMotor;
    }
    /*public Limelight3A getLimelight() {
        return limelight;
    }
    */

    public MotorEx getFlywheelMotor() {
        return flywheelMotor;
    }

    public MotorEx getTurretMotor() {
        return turretMotor;
    }

    public Servo getPitchServo() {
        return pitchServo;
    }

    public AnalogInput getPitchEncoder() {
        return pitchEncoder;
    }

    public MotorEx getIntakeMotor() {
        return intakeMotor;
    }

    public Servo getTransferServo() {
        return transferServo;
    }


    public AnalogInput getTransferEncoder() {
        return transferEncoder;
    }


    public VoltageSensor getVoltageSensor() {
        return voltageSensor;
    }

    public GoBildaPinpointDriver getOdo() {
        return odo;
    }

}
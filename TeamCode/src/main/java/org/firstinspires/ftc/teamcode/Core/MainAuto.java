package org.firstinspires.ftc.teamcode.Core;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Intake.IntakeFSM;
import org.firstinspires.ftc.teamcode.Launcher.LauncherFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferFSM;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@Autonomous(group = "Launcher", name = "MainAuto")
public class MainAuto extends LinearOpMode {

    public static Pose2D endPose = null;

    public NewIntakeTransferHWmap hWmap;
    public HWMap hwMap;
    public MechanumHardwareMap mechanumHardwareMap;
    public IntakeFSM intakeFSM;
    public TransferFSM transferFSM;
    public LauncherFSM launcherFSM;
    public GateFSM gateFSM;
    Pinpoint pinpoint;
    RobotSettings robotSettings;
    AutoPaths autoPaths;
    Logger logger;
    Follower follower;

    private Pose hive1Pose;
    private Pose hive2Pose;

    public static double INTAKE_POWER = 1.0;
    public static double INITIAL_SHOT_DELAY = 3000.0;
    public static double GATE_UP_TIME = 130.0;
    public static double GATE_DOWN_TIME = 1000.0;
    public static int SHOTS_PER_HIVE = 4;

    private final ElapsedTime gateTimer = new ElapsedTime();
    private int pathState = 0;
    private int pollenCount = 0;
    private boolean gateRaised = false;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        logger = new Logger(telemetry);
        robotSettings = RobotSettings.load();
        autoPaths = new AutoPaths(robotSettings);
        mechanumHardwareMap = new MechanumHardwareMap(hardwareMap);
        hwMap = new HWMap(hardwareMap);
        hWmap = new NewIntakeTransferHWmap(hardwareMap);

        hive1Pose = robotSettings.alliance.getAutoHivePose(RobotSettings.AutoHive.HIVE_1);
        hive2Pose = robotSettings.alliance.getAutoHivePose(RobotSettings.AutoHive.HIVE_2);

        pinpoint = new Pinpoint(mechanumHardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(autoPaths.getStartPose());

        transferFSM = new TransferFSM(hWmap, telemetry);
        intakeFSM = new IntakeFSM(hWmap, telemetry, transferFSM);
        gateFSM = new GateFSM(hWmap, telemetry);
        launcherFSM = new LauncherFSM(hwMap, pinpoint, robotSettings, logger);
        launcherFSM.setEnabled(false);
        launcherFSM.setAutoHive(RobotSettings.AutoHive.HIVE_1);

        while (!isStarted() && !isStopRequested()) {
            updatePinpointAndLauncher();

            telemetry.addData("Alliance", robotSettings.alliance);
            telemetry.addData("Selected Path", autoPaths.getSelectedPath());
            telemetry.addData("Hive 1", hive1Pose);
            telemetry.addData("Hive 2", hive2Pose);
            telemetry.addData("X", pinpoint.getX());
            telemetry.addData("Y", pinpoint.getY());
            telemetry.update();
        }

        waitForStart();

        launcherFSM.setEnabled(true);
        gateFSM.MoveDown();
        gateRaised = false;
        gateTimer.reset();

        while (opModeIsActive()) {

            hWmap.getIntakeMotor().motor.setPower(INTAKE_POWER);
            hWmap.getTransferMotor().motor.setPower(0.8);

            updatePinpointAndLauncher();

            boolean shoot = false;

            if (autoPaths.isFarPath()) {

                launcherFSM.setEnabled(false);

                switch (pathState) {
                    case 0:
                        if (!follower.isBusy()) {
                            Path p1 = path1();
                            if (p1 != null) {
                                follower.follow(p1);
                            }
                            setPathState(1);
                        }
                        break;

                    case 1:

                        break;
                }
            } else {

                launcherFSM.setEnabled(true);

                switch (pathState) {

                    case 0:
                        launcherFSM.setAutoHive(RobotSettings.AutoHive.HIVE_1);
                        if (pollenCount >= SHOTS_PER_HIVE && !gateRaised) {
                            pollenCount = 0;
                            setPathState(1);
                        } else {
                            shoot = true;
                        }
                        break;

                    case 1:
                        launcherFSM.setAutoHive(RobotSettings.AutoHive.HIVE_2);
                        Constants.foresightConfig.maxVelocityConstraint.set(10.0);
                        if (!follower.isBusy()) {
                            Path p1 = path1();
                            if (p1 != null) {
                                follower.follow(p1);
                            }
                            setPathState(2);
                        }
                        break;

                    case 2:
                        Constants.foresightConfig.maxVelocityConstraint.set(50.0);
                        if (!follower.isBusy()) {
                            Path p2 = path2();
                            if (p2 != null) {
                                follower.follow(p2);
                            }
                            setPathState(3);
                        }
                        break;

                    case 3:
                        if (!follower.isBusy()) {
                            setPathState(4);
                        }
                        break;

                    case 4:
                        launcherFSM.setAutoHive(RobotSettings.AutoHive.HIVE_1);
                        if (pollenCount >= SHOTS_PER_HIVE && !gateRaised) {
                            Path p3 = path3();
                            if (p3 != null) {
                                follower.follow(p3);
                            }
                            setPathState(5);
                        } else {
                            shoot = !follower.isBusy();
                        }
                        break;

                    case 5:

                        break;
                }
            }

            update(shoot);

            telemetry.addData("Current Path", pathState);
            telemetry.addData("Auto Hive", launcherFSM.getAutoHive());
            telemetry.addData("Elapsed Time", gateTimer.milliseconds());
            telemetry.addData("Is flywheel ready?", launcherFSM.isFlywheelReady());
            telemetry.addData("Flywheel speed", launcherFSM.flywheelFSM.getCurrentRPM());
            telemetry.addData("Flywheel target", launcherFSM.flywheelFSM.getTargetRPM());
            telemetry.addData("Pollen", pollenCount);
            telemetry.update();
        }

        updatePinpointAndLauncher();
        if (endPose != null) {
            pinpoint.setPosition(endPose);
        }
    }

    private void update(boolean shoot) {
        if (shoot && pollenCount < SHOTS_PER_HIVE) {
            double requiredDownTime;
            if (pollenCount == 0) {
                requiredDownTime = INITIAL_SHOT_DELAY;
            } else {
                requiredDownTime = GATE_DOWN_TIME;
            }

            if (!gateRaised) {
                if (gateTimer.milliseconds() >= requiredDownTime && gateFSM.AT_DOWN() && launcherFSM.isFlywheelReady()) {
                    launcherFSM.shotStarted();
                    gateFSM.MoveUp();
                    gateRaised = true;
                    gateTimer.reset();
                }
            } else {
                if (gateTimer.milliseconds() >= GATE_UP_TIME) {
                    gateFSM.MoveDown();
                    gateRaised = false;
                    pollenCount++;
                    gateTimer.reset();
                }
            }
        } else {
            if (gateRaised) {
                gateFSM.MoveDown();
                gateRaised = false;
            }
        }

        gateFSM.updateState();
    }

    private void updatePinpointAndLauncher() {
        follower.update();
        Pose currentPose = follower.pose();
        double ftcX = currentPose.x() - RobotSettings.FIELD_CENTER;
        double ftcY = currentPose.y() - RobotSettings.FIELD_CENTER;
        double ftcHeading = Math.toDegrees(currentPose.heading());

        endPose = new Pose2D(
                DistanceUnit.INCH,
                ftcX,
                ftcY,
                AngleUnit.DEGREES,
                ftcHeading
        );

        pinpoint.updateFromPose(ftcX, ftcY, ftcHeading);
        if (isStarted()) {
            launcherFSM.update();
        }
    }

    public void setPathState(int newState) {
        pathState = newState;
        gateTimer.reset();
    }

    public Path path1() {
        return autoPaths.getPath1();
    }

    public Path path2() {
        return autoPaths.getPath2();
    }

    public Path path3() {
        return autoPaths.getPath3();
    }
}
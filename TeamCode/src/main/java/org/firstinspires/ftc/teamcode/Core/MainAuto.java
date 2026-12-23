package org.firstinspires.ftc.teamcode.Core;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Intake.IntakeFSM;
import org.firstinspires.ftc.teamcode.Launcher.LauncherFSM;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferFSM;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@Autonomous(group = "Launcher", name = "MainAuto")
public class MainAuto extends LinearOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62.7567, 9, 180);
    private final Pose point1 = poseFactory.of(10, 9, 180);
    private final Pose point2 = poseFactory.of(46.8954, 119.0218, 180);
    private final Pose point2Control1 = poseFactory.of(62.2856, 15.3012, 0);
    private final Pose point2Control2 = poseFactory.of(11.7927, 126.4993, 0);
    private final Pose point3 = poseFactory.of(10.0303, 119.2365, 180);

    public NewIntakeTransferHWmap hWmap;
    public HWMap hwMap;
    public MechanumHardwareMap mechanumHardwareMap;
    public IntakeFSM intakeFSM;
    public TransferFSM transferFSM;
    public LauncherFSM launcherFSM;
    public GateFSM gateFSM;
    Pinpoint pinpoint;
    RobotSettings robotSettings;
    Logger logger;
    Follower follower;

    private Pose hive1Pose;
    private Pose hive2Pose;

    public static double BELT_POWER = 1.0;
    public static double TRANSFER_RPM = 700.0;
    public static double INITIAL_WAIT_MS = 6000;
    public static double GATE_UP_MS = 200;
    public static double GATE_DOWN_MS = 300;
    public static int SHOTS_PER_HIVE = 2;

    private final ElapsedTime gateTimer = new ElapsedTime();
    private int pathState = 0;
    private int pollenCount = 0;
    private boolean gateRaisedThisCycle = false;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        logger = new Logger(telemetry);
        robotSettings = RobotSettings.load();
        mechanumHardwareMap = new MechanumHardwareMap(hardwareMap);
        hwMap = new HWMap(hardwareMap);
        hWmap = new NewIntakeTransferHWmap(hardwareMap);

        hive1Pose = robotSettings.alliance.getAutoHivePose(RobotSettings.AutoHive.HIVE_1);
        hive2Pose = robotSettings.alliance.getAutoHivePose(RobotSettings.AutoHive.HIVE_2);

        pinpoint = new Pinpoint(mechanumHardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        transferFSM = new TransferFSM(hWmap, telemetry);
        intakeFSM = new IntakeFSM(hWmap, telemetry, transferFSM);
        gateFSM = new GateFSM(hWmap, telemetry);
        launcherFSM = new LauncherFSM(hwMap, pinpoint, robotSettings, logger);
        launcherFSM.setEnabled(true);
        launcherFSM.setAutoHive(RobotSettings.AutoHive.HIVE_1);

        while (!isStarted() && !isStopRequested()) {
            updateOdometryAndLauncher();

            telemetry.addData("Alliance", robotSettings.alliance);
            telemetry.addData("Hive 1", hive1Pose);
            telemetry.addData("Hive 2", hive2Pose);
            telemetry.addData("X", pinpoint.getX());
            telemetry.addData("Y", pinpoint.getY());
            telemetry.update();
        }

        waitForStart();

        gateFSM.MoveDown();
        gateRaisedThisCycle = false;
        gateTimer.reset();

        while (opModeIsActive()) {
            hWmap.getIntakeMotor().motor.setPower(BELT_POWER);
            hWmap.getTransferMotor().setVelocity(TRANSFER_RPM);

            updateOdometryAndLauncher();

            switch (pathState) {
                case 0:
                    if (pollenCount >= SHOTS_PER_HIVE) {
                        lowerGateAndResetCycle();
                        setPathState(1);
                    } else if (launcherFSM.isFlywheelReady() && gateTimer.milliseconds() >= INITIAL_WAIT_MS) {
                        triggerGateUpShot();
                    }
                    break;

                case 1:
                    gateFSM.MoveDown();
                    Constants.foresightConfig.maxVelocityConstraint.set(20.0);
                    if (!follower.isBusy()) {
                        follower.follow(path1());
                        setPathState(2);
                    }
                    break;

                case 2:
                    gateFSM.MoveDown();
                    Constants.foresightConfig.maxVelocityConstraint.set(50.0);
                    if (!follower.isBusy()) {
                        follower.follow(path2());
                        setPathState(3);
                    }
                    break;

                case 3:
                    gateFSM.MoveDown();
                    if (!follower.isBusy()) {
                        launcherFSM.setAutoHive(RobotSettings.AutoHive.HIVE_2);
                        pollenCount = 0;
                        gateRaisedThisCycle = false;
                        setPathState(4);
                    }
                    break;

                case 4:
                    if (pollenCount >= SHOTS_PER_HIVE) {
                        lowerGateAndResetCycle();
                        follower.follow(path3());
                        setPathState(5);
                    } else if (launcherFSM.isFlywheelReady() && !follower.isBusy()) {
                        triggerGateUpShot();
                    }
                    break;

                case 5:
                    gateFSM.MoveDown();
                    break;
            }

            if (gateRaisedThisCycle) {
                if (gateTimer.milliseconds() >= GATE_UP_MS) {
                    gateFSM.MoveDown();
                    gateRaisedThisCycle = false;
                    gateTimer.reset();
                }
            }

            gateFSM.updateState();

            telemetry.addData("Current Path", pathState);
            telemetry.addData("Gate Raised", gateRaisedThisCycle);
            telemetry.addData("Transfer Target RPM", TRANSFER_RPM);
            telemetry.addData("Auto Hive", launcherFSM.getAutoHive());
            telemetry.addData("X", pinpoint.getX());
            telemetry.addData("Y", pinpoint.getY());
            telemetry.addData("Elapsed Time", gateTimer.milliseconds());
            telemetry.addData("Pollen", pollenCount);
            telemetry.addData("Is ready to launch: ", launcherFSM.isReadyToLaunch());
            telemetry.update();
        }
    }

    private void triggerGateUpShot() {
        if (!gateRaisedThisCycle && gateTimer.milliseconds() >= GATE_DOWN_MS) {
            launcherFSM.shotStarted();
            gateFSM.MoveUp();
            pollenCount++;
            gateRaisedThisCycle = true;
            gateTimer.reset();
        }
    }

    private void lowerGateAndResetCycle() {
        gateFSM.MoveDown();
        gateRaisedThisCycle = false;
    }

    private void updateOdometryAndLauncher() {
        follower.update();
        Pose currentPose = follower.pose();
        double ftcX = currentPose.x() - RobotSettings.FIELD_CENTER;
        double ftcY = currentPose.y() - RobotSettings.FIELD_CENTER;
        double ftcHeading = Math.toDegrees(currentPose.heading());
        pinpoint.updateFromPose(ftcX, ftcY, ftcHeading);
        launcherFSM.update();
    }

    public void setPathState(int newState) {
        pathState = newState;
        gateTimer.reset();
    }

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path2() {
        return Paths.curve(point1, point2Control1, point2Control2, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }
}
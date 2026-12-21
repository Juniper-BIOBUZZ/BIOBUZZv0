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
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Launcher.LauncherFSM;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Transfer.GateFSM;
import org.firstinspires.ftc.teamcode.Transfer.TransferFSM;


@Config
@Autonomous(group = "Launcher", name = "MainAuto")
public class MainAuto extends LinearOpMode {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62, 10, 180);
    private final Pose path1 = poseFactory.of(10, 10, 180);
    private final Pose point2Start = poseFactory.of(10, 10, 180);
    private final Pose point2 = poseFactory.of(37, 10, 180);
    private final Pose point3 = poseFactory.of(37, 120, 180);
    private final Pose point4 = poseFactory.of(11, 120, 180);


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


    private final ElapsedTime gateTimer = new ElapsedTime();
    int pathState = 0;

    public static final double PATH1_SPEED = 20;
    public static final double PATH2_SPEED = 1000;
    public static final double PATH3_SPEED = 1000;
    public static final double PATH4_SPEED = 1000;


    @Override
    public void runOpMode() throws InterruptedException {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        logger = new Logger(telemetry);
        robotSettings = RobotSettings.load();
        mechanumHardwareMap = new MechanumHardwareMap(hardwareMap);
        hwMap = new HWMap(hardwareMap);
        hWmap = new NewIntakeTransferHWmap(hardwareMap);

        pinpoint = new Pinpoint(mechanumHardwareMap);
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, start.x(), start.y(), AngleUnit.RADIANS, start.heading()));

        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        transferFSM = new TransferFSM(hWmap, telemetry);
        intakeFSM = new IntakeFSM(hWmap, telemetry, transferFSM);
        gateFSM = new GateFSM(hWmap, telemetry);
        launcherFSM = new LauncherFSM(hwMap, pinpoint, robotSettings, logger);
        launcherFSM.setEnabled(true);

        while (!isStarted() && !isStopRequested()) {
            pinpoint.update();
            follower.update();
            telemetry.addData("Pinpoint Position Set", pinpoint.positionSet());
            telemetry.addData("X", pinpoint.getX());
            telemetry.addData("Y", pinpoint.getY());
            telemetry.update();
        }

        waitForStart();

        gateFSM.MoveDown();
        setPathState(0);

        while (opModeIsActive()) {

            hWmap.getIntakeMotor().motor.setPower(1);
            hWmap.getTransferMotor().motor.setPower(1);

            launcherFSM.update();
            follower.update();
            pinpoint.update();
            telemetry.update();
            gateFSM.updateState();

            switch (pathState) {
                case 0:
                    if (gateTimer.milliseconds() > 6000) {
                        gateFSM.MoveUp();
                        setPathState(1);
                    }
                    break;

                case 1:
                    Constants.foresightConfig.maxVelocityConstraint.set(PATH1_SPEED);
                    if (!follower.isBusy() && gateTimer.milliseconds() > 1000) {
                        gateFSM.MoveDown();
                        follower.follow(path1());
                        setPathState(2);
                    }
                    break;

                case 2:
                    Constants.foresightConfig.maxVelocityConstraint.set(PATH2_SPEED);
                    if (!follower.isBusy()) {
                        follower.follow(path2());
                        setPathState(3);
                    }
                    break;

                case 3:
                    Constants.foresightConfig.maxVelocityConstraint.set(PATH3_SPEED);
                    if (!follower.isBusy() && gateTimer.milliseconds() > 6000) {
                        gateFSM.MoveUp();
                        follower.follow(path3());
                        setPathState(4);
                    }
                    break;

                case 4:
                    Constants.foresightConfig.maxVelocityConstraint.set(PATH4_SPEED);
                    if (!follower.isBusy() && gateTimer.milliseconds() > 1000) {
                        gateFSM.MoveDown();
                        follower.follow(path4());
                        setPathState(5);
                    }
                    break;

                case 5:

                    break;
            }

            telemetry.addData("Current Path", pathState);
            telemetry.addData("X", pinpoint.getX());
            telemetry.addData("Y", pinpoint.getY());
            telemetry.addData("Elapsed Time", gateTimer.milliseconds());
        }
    }

    public void setPathState(int newState) {
        pathState = newState;
        gateTimer.reset();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }
}
package org.firstinspires.ftc.teamcode.Core;

import com.acmerobotics.dashboard.config.Config;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;

@Config
public class RobotSettings {

    public static double HIVE_Y = 12.75;
    public static double CELL_X = 12.6;

    public static double FIELD_SIZE = 141.5;
    public static double FIELD_CENTER = FIELD_SIZE / 2.0;
    public static double SECOND_HIVE_X = 11;
    public static double SECOND_HIVE_Y = 0.0;

    public static double ROBOT_HALF_LENGTH = 10.25;
    public static double START_X = 60.5;
    public static double START_Y = 24;
    public static double FLOWER_START_Y = 7.3;
    public static double START_HEADING = 180;

    public enum AutoHive {
        HIVE_1(0.0, 0.0, 0.0),
        HIVE_2(SECOND_HIVE_X, SECOND_HIVE_Y, 0.0);

        private final double offsetX;
        private final double offsetY;
        private final double headingOffsetDeg;

        AutoHive(double offsetX, double offsetY, double headingOffsetDeg) {
            this.offsetX = offsetX;
            this.offsetY = offsetY;
            this.headingOffsetDeg = headingOffsetDeg;
        }

        public Pose toPedroPose(Alliance alliance, Cell cell) {
            Pose2D base = alliance.getCell(cell);

            double ftcX = base.getX(DistanceUnit.INCH)
                    + (alliance == Alliance.RED ? -offsetX : offsetX);
            double ftcY = base.getY(DistanceUnit.INCH)
                    + (alliance == Alliance.RED ? offsetY : -offsetY);

            double fieldX = FIELD_CENTER + ftcX;
            double fieldY = FIELD_CENTER + ftcY;

            double headingDeg = AngleUnit.normalizeDegrees(
                    base.getHeading(AngleUnit.DEGREES) + headingOffsetDeg
            );

            return new Pose(fieldX, fieldY, Math.toRadians(headingDeg));
        }
    }

    public enum Alliance {
        RED(1, Cell.AUDIENCE_SIDE),
        BLUE(-1, Cell.FAR_SIDE);

        private final int side;
        private final Cell startUpCell;

        Alliance(int side, Cell startUpCell) {
            this.side = side;
            this.startUpCell = startUpCell;
        }

        public Pose2D getCell(Cell cell) {
            double x = cell == Cell.AUDIENCE_SIDE
                    ? -CELL_X
                    : CELL_X;

            return new Pose2D(
                    DistanceUnit.INCH,
                    x,
                    side * HIVE_Y,
                    AngleUnit.DEGREES,
                    0
            );
        }

        public Pose getAutoHivePose(Cell cell, AutoHive hive) {
            return hive.toPedroPose(this, cell);
        }

        public Pose getAutoHivePose(AutoHive hive) {
            return hive.toPedroPose(this, startUpCell);
        }

        public Cell startUpCell() {
            return startUpCell;
        }

        public Pose2D getGoalPos() {
            return getCell(startUpCell);
        }
    }

    public enum Cell {
        AUDIENCE_SIDE,
        FAR_SIDE;

        public Cell other() {
            return this == AUDIENCE_SIDE
                    ? FAR_SIDE
                    : AUDIENCE_SIDE;
        }
    }

    public enum DistanceMethod {
        LIMELIGHT_ONLY,
        PINPOINT_ONLY,
        LIMELIGHT_AND_PINPOINT
    }

    public enum StartSide {
        HIVE_SIDE,
        FLOWER_SIDE;

        @Override
        public String toString() {
            return this == HIVE_SIDE
                    ? "HIVE SIDE"
                    : "FLOWER SIDE";
        }
    }

    public static Alliance SELECTED_ALLIANCE = Alliance.RED;
    public static StartSide START_SIDE = StartSide.HIVE_SIDE;

    public enum StartPos {
        RED_AUDIENCE_WALL(Alliance.RED, StartSide.HIVE_SIDE),
        RED_FAR_WALL(Alliance.RED, StartSide.FLOWER_SIDE),
        BLUE_BACK_WALL(Alliance.BLUE, StartSide.HIVE_SIDE),
        BLUE_FAR_WALL(Alliance.BLUE, StartSide.FLOWER_SIDE);

        private final Alliance alliance;
        private final StartSide startSide;

        StartPos(Alliance alliance, StartSide startSide) {
            this.alliance = alliance;
            this.startSide = startSide;
        }

        public Alliance getAlliance() {
            return alliance;
        }

        public StartSide getSide() {
            return startSide;
        }

        public Pose2D getPose2D() {
            double heading = alliance == Alliance.RED
                    ? START_HEADING
                    : AngleUnit.normalizeDegrees(START_HEADING + 180);

            double y = startSide == StartSide.HIVE_SIDE
                    ? START_Y
                    : FLOWER_START_Y;

            if (alliance == Alliance.BLUE) {
                y = -y;
            }

            double x = alliance == Alliance.RED
                    ? -START_X
                    : START_X;

            if (startSide == StartSide.FLOWER_SIDE) {
                x = -x;
                heading = AngleUnit.normalizeDegrees(heading + 180);
            }

            return new Pose2D(
                    DistanceUnit.INCH,
                    x,
                    y,
                    AngleUnit.DEGREES,
                    AngleUnit.normalizeDegrees(heading)
            );
        }

        public static StartPos forAllianceAndSide(
                Alliance alliance,
                StartSide side
        ) {
            if (alliance == Alliance.RED) {
                return side == StartSide.FLOWER_SIDE
                        ? RED_FAR_WALL
                        : RED_AUDIENCE_WALL;
            }

            return side == StartSide.FLOWER_SIDE
                    ? BLUE_FAR_WALL
                    : BLUE_BACK_WALL;
        }

        public static StartPos forAlliance(Alliance alliance) {
            return forAllianceAndSide(alliance, START_SIDE);
        }

        @Override
        public String toString() {
            return alliance + " " + startSide;
        }
    }

    public Alliance alliance;
    public DistanceMethod distanceMethod;
    public StartPos startPosState;

    private static final String FILENAME = "RobotSettings.json";

    public RobotSettings() {
        alliance = SELECTED_ALLIANCE;
        distanceMethod = DistanceMethod.PINPOINT_ONLY;
        startPosState = StartPos.forAllianceAndSide(
                alliance,
                START_SIDE
        );
    }

    public void setStartPosition(
            Alliance newAlliance,
            StartSide side
    ) {
        alliance = newAlliance;
        SELECTED_ALLIANCE = newAlliance;
        START_SIDE = side;

        startPosState = StartPos.forAllianceAndSide(
                newAlliance,
                side
        );
    }

    public boolean updateSelection(Gamepad gamepad) {
        if (gamepad == null) {
            return false;
        }

        Alliance newAlliance = alliance;

        StartSide newSide = startPosState != null
                ? startPosState.getSide()
                : START_SIDE;

        if (gamepad.b) {
            newAlliance = Alliance.RED;
        } else if (gamepad.a) {
            newAlliance = Alliance.BLUE;
        }

        if (gamepad.dpad_up) {
            newSide = StartSide.HIVE_SIDE;
        } else if (gamepad.dpad_down) {
            newSide = StartSide.FLOWER_SIDE;
        }

        StartPos newPosition = StartPos.forAllianceAndSide(
                newAlliance,
                newSide
        );

        if (alliance != newAlliance
                || startPosState != newPosition) {
            setStartPosition(newAlliance, newSide);
            save();
            return true;
        }

        return false;
    }

    public void save() {
        File file = AppUtil.getInstance()
                .getSettingsFile(FILENAME);

        Gson gson = new GsonBuilder()
                .setPrettyPrinting()
                .create();

        try (FileWriter writer = new FileWriter(file)) {
            gson.toJson(this, writer);
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    public static RobotSettings load() {
        RobotSettings defaults = new RobotSettings();

        File file = AppUtil.getInstance()
                .getSettingsFile(FILENAME);

        try (FileReader reader = new FileReader(file)) {
            RobotSettings loaded = new Gson().fromJson(
                    reader,
                    RobotSettings.class
            );

            if (loaded == null) {
                return defaults;
            }

            if (loaded.alliance == null) {
                loaded.alliance = defaults.alliance;
            }

            if (loaded.distanceMethod == null) {
                loaded.distanceMethod = defaults.distanceMethod;
            }

            if (loaded.startPosState == null
                    || loaded.startPosState.getAlliance() != loaded.alliance) {
                loaded.startPosState = StartPos.forAllianceAndSide(
                        loaded.alliance,
                        START_SIDE
                );
            }

            SELECTED_ALLIANCE = loaded.alliance;
            START_SIDE = loaded.startPosState.getSide();

            return loaded;

        } catch (Exception e) {
            return defaults;
        }
    }
}
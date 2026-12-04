
package org.firstinspires.ftc.teamcode.Core;

import com.acmerobotics.dashboard.config.Config;
import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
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

    public static double ROBOT_HALF_LENGTH = 10.25;
    public static double START_Y = 24;
    public static double START_HEADING = 180;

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
        NEAR,
        FAR
    }

    public static Alliance SELECTED_ALLIANCE = Alliance.RED;
    public static StartSide START_SIDE = StartSide.NEAR;

    public enum StartPos {
        RED_AUDIENCE_WALL(Alliance.RED, StartSide.NEAR),
        RED_FAR_WALL(Alliance.RED, StartSide.FAR),
        BLUE_BACK_WALL(Alliance.BLUE, StartSide.NEAR),
        BLUE_FAR_WALL(Alliance.BLUE, StartSide.FAR);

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
            double wallX = 72 - ROBOT_HALF_LENGTH;

            double heading = alliance == Alliance.RED
                    ? START_HEADING
                    : AngleUnit.normalizeDegrees(START_HEADING + 180);

            double y = alliance == Alliance.RED
                    ? START_Y
                    : -START_Y;

            double x = alliance == Alliance.RED
                    ? -wallX
                    : wallX;

            if (startSide == StartSide.FAR) {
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
                return side == StartSide.FAR
                        ? RED_FAR_WALL
                        : RED_AUDIENCE_WALL;
            }

            return side == StartSide.FAR
                    ? BLUE_FAR_WALL
                    : BLUE_BACK_WALL;
        }

        public static StartPos forAlliance(Alliance alliance) {
            return forAllianceAndSide(alliance, START_SIDE);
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
            newSide = StartSide.NEAR;
        } else if (gamepad.dpad_down) {
            newSide = StartSide.FAR;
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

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

            double ftcX = base.getX(DistanceUnit.INCH);
            if (alliance == Alliance.RED) {
                ftcX += -offsetX;
            } else {
                ftcX += offsetX;
            }

            double ftcY = base.getY(DistanceUnit.INCH);
            if (alliance == Alliance.RED) {
                ftcY += offsetY;
            } else {
                ftcY += -offsetY;
            }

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
            double x;
            if (cell == Cell.AUDIENCE_SIDE) {
                x = -CELL_X;
            } else {
                x = CELL_X;
            }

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

    public enum Location {
        UPPER,
        LOWER,
    }

    public enum Cell {
        AUDIENCE_SIDE,
        FAR_SIDE;

        public Cell other() {
            if (this == AUDIENCE_SIDE) {
                return FAR_SIDE;
            } else {
                return AUDIENCE_SIDE;
            }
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
            if (this == HIVE_SIDE) {
                return "HIVE SIDE";
            } else {
                return "FLOWER SIDE";
            }
        }
    }

    public static Alliance SELECTED_ALLIANCE = Alliance.RED;
    public static StartSide START_SIDE = StartSide.HIVE_SIDE;
    public static Location STARTING_LOCATION = Location.LOWER;

    public enum StartPos {
        RED_AUDIENCE_WALL_UPPER(Alliance.RED, StartSide.HIVE_SIDE, Location.UPPER),
        RED_AUDIENCE_WALL_LOWER(Alliance.RED, StartSide.HIVE_SIDE, Location.LOWER),
        RED_FAR_WALL_UPPER(Alliance.RED, StartSide.FLOWER_SIDE, Location.UPPER),
        RED_FAR_WALL_LOWER(Alliance.RED, StartSide.FLOWER_SIDE, Location.LOWER),
        BLUE_BACK_WALL_UPPER(Alliance.BLUE, StartSide.HIVE_SIDE, Location.UPPER),
        BLUE_BACK_WALL_LOWER(Alliance.BLUE, StartSide.HIVE_SIDE, Location.LOWER),
        BLUE_FAR_WALL_UPPER(Alliance.BLUE, StartSide.FLOWER_SIDE, Location.UPPER),
        BLUE_FAR_WALL_LOWER(Alliance.BLUE, StartSide.FLOWER_SIDE, Location.LOWER);

        private final Alliance alliance;
        private final StartSide startSide;
        private final Location location;

        StartPos(Alliance alliance, StartSide startSide, Location location) {
            this.alliance = alliance;
            this.startSide = startSide;
            this.location = location;
        }

        public Alliance getAlliance() {
            return alliance;
        }

        public StartSide getSide() {
            return startSide;
        }

        public Location getLocation() {
            return location;
        }

        public Pose2D getPose2D() {
            double heading;
            if (alliance == Alliance.RED) {
                heading = START_HEADING;
            } else {
                heading = AngleUnit.normalizeDegrees(START_HEADING + 180);
            }

            double y;
            if (startSide == StartSide.HIVE_SIDE) {
                y = START_Y;
            } else {
                y = FLOWER_START_Y;
            }

            if (alliance == Alliance.BLUE) {
                y = -y;
            }

            double x;
            if (alliance == Alliance.RED) {
                x = -START_X;
            } else {
                x = START_X;
            }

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
                StartSide side,
                Location location
        ) {
            Location loc;
            if (location != null) {
                loc = location;
            } else {
                loc = Location.LOWER;
            }

            if (alliance == Alliance.RED) {
                if (side == StartSide.FLOWER_SIDE) {
                    if (loc == Location.UPPER) {
                        return RED_FAR_WALL_UPPER;
                    } else {
                        return RED_FAR_WALL_LOWER;
                    }
                } else {
                    if (loc == Location.UPPER) {
                        return RED_AUDIENCE_WALL_UPPER;
                    } else {
                        return RED_AUDIENCE_WALL_LOWER;
                    }
                }
            } else {
                if (side == StartSide.FLOWER_SIDE) {
                    if (loc == Location.UPPER) {
                        return BLUE_FAR_WALL_UPPER;
                    } else {
                        return BLUE_FAR_WALL_LOWER;
                    }
                } else {
                    if (loc == Location.UPPER) {
                        return BLUE_BACK_WALL_UPPER;
                    } else {
                        return BLUE_BACK_WALL_LOWER;
                    }
                }
            }
        }

        public static StartPos forAlliance(Alliance alliance) {
            return forAllianceAndSide(alliance, START_SIDE, STARTING_LOCATION);
        }

        @Override
        public String toString() {
            return alliance + " " + startSide + " " + location;
        }
    }

    public Alliance alliance;
    public Location location;
    public DistanceMethod distanceMethod;
    public StartPos startPosState;

    private static final String FILENAME = "RobotSettings.json";

    public RobotSettings() {
        alliance = SELECTED_ALLIANCE;
        if (STARTING_LOCATION != null) {
            location = STARTING_LOCATION;
        } else {
            location = Location.LOWER;
        }
        distanceMethod = DistanceMethod.PINPOINT_ONLY;
        startPosState = StartPos.forAllianceAndSide(
                alliance,
                START_SIDE,
                location
        );
    }

    public void setStartPosition(
            Alliance newAlliance,
            StartSide side,
            Location newLocation
    ) {
        alliance = newAlliance;
        if (newLocation != null) {
            location = newLocation;
        } else {
            location = Location.LOWER;
        }
        SELECTED_ALLIANCE = newAlliance;
        START_SIDE = side;
        STARTING_LOCATION = location;

        startPosState = StartPos.forAllianceAndSide(
                newAlliance,
                side,
                location
        );
    }

    public void setStartPosition(
            Alliance newAlliance,
            StartSide side
    ) {
        Location defaultLoc;
        if (location != null) {
            defaultLoc = location;
        } else {
            defaultLoc = Location.LOWER;
        }
        setStartPosition(newAlliance, side, defaultLoc);
    }

    public boolean updateSelection(Gamepad gamepad) {
        if (gamepad == null) {
            return false;
        }

        Alliance newAlliance = alliance;
        Location newLocation;
        if (location != null) {
            newLocation = location;
        } else {
            newLocation = Location.LOWER;
        }

        StartSide newSide;
        if (startPosState != null) {
            newSide = startPosState.getSide();
        } else {
            newSide = START_SIDE;
        }

        if (gamepad.x) {
            newLocation = Location.LOWER;
        } else if (gamepad.y) {
            newLocation = Location.UPPER;
        }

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
                newSide,
                newLocation
        );

        if (alliance != newAlliance || location != newLocation || startPosState != newPosition) {
            setStartPosition(newAlliance, newSide, newLocation);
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

            if (loaded.location == null) {
                loaded.location = defaults.location;
            }

            if (loaded.distanceMethod == null) {
                loaded.distanceMethod = defaults.distanceMethod;
            }

            if (loaded.startPosState == null
                    || loaded.startPosState.getAlliance() != loaded.alliance
                    || loaded.startPosState.getLocation() != loaded.location) {
                StartSide defaultSide;
                if (loaded.startPosState != null) {
                    defaultSide = loaded.startPosState.getSide();
                } else {
                    defaultSide = START_SIDE;
                }
                loaded.startPosState = StartPos.forAllianceAndSide(
                        loaded.alliance,
                        defaultSide,
                        loaded.location
                );
            }

            SELECTED_ALLIANCE = loaded.alliance;
            if (loaded.startPosState != null) {
                START_SIDE = loaded.startPosState.getSide();
            }
            STARTING_LOCATION = loaded.location;

            return loaded;

        } catch (Exception e) {
            return defaults;
        }
    }
}

package org.firstinspires.ftc.teamcode.Core;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class AutoPaths {

    public enum path {
        RED_CLOSE_LOWER,
        RED_CLOSE_UPPER,
        RED_FAR_LOWER,
        RED_FAR_UPPER,
        BLUE_CLOSE_LOWER,
        BLUE_CLOSE_UPPER,
        BLUE_FAR_LOWER,
        BLUE_FAR_UPPER,
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private path selectedPath;

    public AutoPaths() {
        this(path.RED_CLOSE_LOWER);
    }

    public AutoPaths(path selectedPath) {
        this.selectedPath = selectedPath;
    }

    public AutoPaths(RobotSettings settings) {
        this.selectedPath = fromSettings(settings);
    }

    public void setSelectedPath(path selectedPath) {
        this.selectedPath = selectedPath;
    }

    public path getSelectedPath() {
        return selectedPath;
    }

    public boolean isFarPath() {
        return isFarPath(selectedPath);
    }

    public static boolean isFarPath(path p) {
        return p == path.RED_FAR_LOWER || p == path.RED_FAR_UPPER || p == path.BLUE_FAR_LOWER || p == path.BLUE_FAR_UPPER;
    }

    public boolean isClosePath() {
        return !isFarPath();
    }

    public static path fromSettings(RobotSettings settings) {
        if (settings == null) return path.RED_CLOSE_LOWER;

        boolean isRed = settings.alliance == RobotSettings.Alliance.RED;
        boolean isClose = settings.startPosState != null && settings.startPosState.getSide() == RobotSettings.StartSide.HIVE_SIDE;
        boolean isUpper = settings.location == RobotSettings.Location.UPPER;

        if (isRed) {
            if (isClose) {
                if (isUpper) {
                    return path.RED_CLOSE_UPPER;
                } else {
                    return path.RED_CLOSE_LOWER;
                }
            } else {
                if (isUpper) {
                    return path.RED_FAR_UPPER;
                } else {
                    return path.RED_FAR_LOWER;
                }
            }
        } else {
            if (isClose) {
                if (isUpper) {
                    return path.BLUE_CLOSE_UPPER;
                } else {
                    return path.BLUE_CLOSE_LOWER;
                }
            } else {
                if (isUpper) {
                    return path.BLUE_FAR_UPPER;
                } else {
                    return path.BLUE_FAR_LOWER;
                }
            }
        }
    }

    public Pose getStartPose() {
        return getStartPose(selectedPath);
    }

    public Pose getStartPose(path targetPath) {
        switch (targetPath) {
            case RED_CLOSE_LOWER:
            case RED_CLOSE_UPPER:
                return poseFactory.of(62.7567, 9, 180);

            case RED_FAR_LOWER:
            case RED_FAR_UPPER:
                return poseFactory.of(9, 134, 270);

            case BLUE_CLOSE_LOWER:
            case BLUE_CLOSE_UPPER:
                return poseFactory.of(78, 133, 0);

            case BLUE_FAR_LOWER:
            case BLUE_FAR_UPPER:
                return poseFactory.of(133, 8, -90);

            default:
                return poseFactory.of(62.7567, 9, 180);
        }
    }

    public Path getPath1() {
        return getPath1(selectedPath);
    }

    public Path getPath1(path targetPath) {
        Pose start = getStartPose(targetPath);

        switch (targetPath) {
            case RED_CLOSE_LOWER:
            case RED_CLOSE_UPPER: {
                Pose point1 = poseFactory.of(10, 9, 180);
                return Paths.line(start, point1).constant(point1);
            }
            case RED_FAR_LOWER: {
                Pose point1 = poseFactory.of(9, 95, 270);
                return Paths.line(start, point1).constant(point1);
            }
            case RED_FAR_UPPER: {
                Pose point1 = poseFactory.of(9, 117, 270);
                return Paths.line(start, point1).constant(point1);
            }
            case BLUE_CLOSE_LOWER:
            case BLUE_CLOSE_UPPER: {
                Pose point1 = poseFactory.of(130, 133.13, 0);
                return Paths.line(start, point1).constant(point1);
            }
            case BLUE_FAR_LOWER: {
                Pose point1 = poseFactory.of(133, 30, -90);
                return Paths.line(start, point1).constant(point1);
            }
            case BLUE_FAR_UPPER: {
                Pose point1 = poseFactory.of(133, 50, -90);
                return Paths.line(start, point1).constant(point1);
            }
            default:
                return null;
        }
    }

    public Path getPath2() {
        return getPath2(selectedPath);
    }

    public Path getPath2(path targetPath) {
        switch (targetPath) {
            case RED_CLOSE_LOWER:
            case RED_CLOSE_UPPER: {
                Pose point1 = poseFactory.of(10, 9, 180);
                Pose point2 = poseFactory.of(58.2457, 119.0218, 180);
                Pose point2Control1 = poseFactory.of(62.2856, 15.3012, 0);
                Pose point2Control2 = poseFactory.of(11.036, 127.1299, 0);
                return Paths.curve(point1, point2Control1, point2Control2, point2).constant(point2);
            }
            case BLUE_CLOSE_LOWER:
            case BLUE_CLOSE_UPPER: {
                Pose point1 = poseFactory.of(130, 133.13, 0);
                Pose point2 = poseFactory.of(82.62, 22, 0);
                Pose point2Control1 = poseFactory.of(78.1962, 123.591, 0);
                Pose point2Control2 = poseFactory.of(138.8583, 4.166, 0);
                return Paths.curve(point1, point2Control1, point2Control2, point2).constant(point2);
            }
            case RED_FAR_LOWER:
            case RED_FAR_UPPER:
            case BLUE_FAR_LOWER:
            case BLUE_FAR_UPPER:
            default:
                return null;
        }
    }

    public Path getPath3() {
        return getPath3(selectedPath);
    }

    public Path getPath3(path targetPath) {
        switch (targetPath) {
            case RED_CLOSE_LOWER: {
                Pose point2 = poseFactory.of(58.2457, 119.0218, 180);
                Pose point3 = poseFactory.of(10.1564, 100, 270);
                Pose point3Control1 = poseFactory.of(3.3842, 62.915, 0);
                return Paths.curve(point2, point3Control1, point3).constant(point3);
            }
            case RED_CLOSE_UPPER: {
                Pose point2 = poseFactory.of(58.2457, 119.0218, 180);
                Pose point3 = poseFactory.of(10.1564, 119.1104, 270);
                return Paths.line(point2, point3).constant(point3);
            }
            case BLUE_CLOSE_LOWER: {
                Pose point2 = poseFactory.of(82.62, 22, 0);
                Pose point3 = poseFactory.of(133.2353, 22, -90);
                return Paths.line(point2, point3).constant(point3);
            }
            case BLUE_CLOSE_UPPER: {
                Pose point2 = poseFactory.of(82.62, 22, 0);
                Pose point3 = poseFactory.of(133.2353, 45, -90);
                Pose point3Control1 = poseFactory.of(136.1672, 69.7674, 0);
                return Paths.curve(point2, point3Control1, point3).constant(point3);
            }
            case RED_FAR_LOWER:
            case RED_FAR_UPPER:
            case BLUE_FAR_LOWER:
            case BLUE_FAR_UPPER:
            default:
                return null;
        }
    }

    public Path path1() {
        return getPath1();
    }

    public Path path2() {
        return getPath2();
    }

    public Path path3() {
        return getPath3();
    }

    public Pose start() {
        return getStartPose();
    }
}

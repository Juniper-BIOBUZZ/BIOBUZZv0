package org.firstinspires.ftc.teamcode.Launcher;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.Core.HWMap;
import org.firstinspires.ftc.teamcode.Core.Logger;
import org.firstinspires.ftc.teamcode.Core.Pinpoint;
import org.firstinspires.ftc.teamcode.Core.RobotSettings;

@Config
public class LauncherFSM {

    public final TurretFSM turretFSM;
    public final PitchFSM pitchFSM;
    public final FlywheelFSM flywheelFSM;
    public final PositionFSM positionFSM;

    private final Logger logger;

    private boolean enabled = false;
    private boolean manual = false;

    private double manualRPM = 0;
    private double manualHood = 0;
    private double manualTurret = 0;

    private double lowestRPMThisShot = 0;

    public LauncherFSM(HWMap hwMap, Pinpoint pinpoint, RobotSettings settings, Logger logger) {
        this.logger = logger;

        turretFSM = new TurretFSM(hwMap, logger);
        pitchFSM = new PitchFSM(hwMap, logger);
        flywheelFSM = new FlywheelFSM(hwMap, logger);
        positionFSM = new PositionFSM(pinpoint, settings, logger);
    }

    public void update() {
        positionFSM.updateState();

        double rpm = manual ? manualRPM : positionFSM.getTargetRPM();
        double hoodTarget = manual ? manualHood : positionFSM.getHoodTarget();

        boolean trackingValid = positionFSM.isTrackingValid();
        double turretTarget = manual ? manualTurret : positionFSM.getTurretTarget();
        boolean allowTurret = manual || trackingValid;

        if (allowTurret) {
            turretFSM.setTargetAngle(turretTarget);
        }
        turretFSM.updateState(allowTurret);

        double targetFlywheelRPM = (!enabled || (!manual && !trackingValid)) ? 0 : rpm;
        flywheelFSM.setTargetRPM(targetFlywheelRPM);
        flywheelFSM.updateState();

        if (allowTurret) {
            pitchFSM.setTargetPosition(hoodTarget);
        }
        pitchFSM.updateState();
    }

    public boolean isReadyToLaunch() {
        return flywheelFSM.getState() == FlywheelFSM.State.MOVING_AT_SPEED
                && pitchFSM.getState() == PitchFSM.State.AT_POS
                && turretFSM.getState() == TurretFSM.State.AT_POS;
    }

    public boolean isFlywheelReady() {
        return flywheelFSM.AT_SPEED();
    }

    public boolean isReady() {
        return isReadyToLaunch();
    }

    public void shotStarted() {
        if (enabled && positionFSM.isTrackingValid()) {
            lowestRPMThisShot = flywheelFSM.getCurrentRPM();
        }
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    public void toggleEnabled() {
        enabled = !enabled;
    }

    public boolean isEnabled() {
        return enabled;
    }

    public void setManual(boolean manual, double rpm, double hood, double turret) {
        this.manual = manual;
        manualRPM = rpm;
        manualHood = hood;
        manualTurret = turret;
    }

    public void switchCell() {
        positionFSM.switchCell();
    }

    public void setAutoHive(RobotSettings.AutoHive hive) {
        positionFSM.setAutoHive(hive);
    }

    public void setAutoHive(RobotSettings.Cell cell, RobotSettings.AutoHive hive) {
        positionFSM.setAutoHive(cell, hive);
    }

    public void clearAutoHive() {
        positionFSM.clearAutoHive();
    }

    public RobotSettings.AutoHive getAutoHive() {
        return positionFSM.getAutoHive();
    }

    public void log() {
        logger.log("<font color='yellow'>----------LAUNCHER----------</font>", "", Logger.LogLevels.PRODUCTION);
        logger.log("Launcher ready", isReadyToLaunch() ? "<font color='green'>YES</font>" : "<font color='red'>NO</font>", Logger.LogLevels.PRODUCTION);
        logger.log("Launcher mode", manual ? "manual" : "auto", Logger.LogLevels.DEBUG);
        logger.log("Enabled", enabled ? "<font color='green'>YES</font>" : "<font color='red'>NO</font>", Logger.LogLevels.PRODUCTION);

        positionFSM.log();
        turretFSM.log();
        pitchFSM.log();
        flywheelFSM.log();
    }
}
# Launcher FSM Refactoring Implementation Plan

## Goal
Refactor the existing launcher FSM architecture to match the specification in `launcher_fsm_refactoring_implementation_guide_final.md`. The refactoring simplifies the high-level coordinator (`LauncherFSM`) and standardizes the four low-level FSMs (`FlywheelFSM`, `PitchFSM`, `PositionFSM`, `TurretFSM`) with consistent state enums and update patterns, while preserving existing hardware interfaces and lookup-map behavior.

---

## User Review Required

> [!IMPORTANT]
> **Breaking Changes to Public APIs**
> - `LauncherFSM.State` enum will change from `{OFF, AIMING, READY, FIRING, RECOVERING, FAULTED}` to a simpler coordination role (readiness check only)
> - `FlywheelFSM.State` enum renames `SPINNING_UP` → `RAMPING_UP`, `AT_SPEED` → `MOVING_AT_SPEED`
> - `PitchFSM.State` enum changes from `{ALIGNING, ALIGNED, FAULTED}` to `{MOVING_TO_POS, AT_POS}` — **FAULTED state removed**
> - `TurretFSM.State` enum changes from `{ALIGNING, ALIGNED, FAULTED}` to `{MOVING_TO_POS, AT_POS}` — **FAULTED state removed**
> - `PositionFSM.State` enum removed entirely (spec says no PositionFSM state)
> - `LauncherFSM.isReady()` → `isReadyToLaunch()` with simpler condition
> - `LauncherFSM.shotStarted()`, `setManual()`, `switchCell()`, `getState()` — **removed** (not in spec)
> - `FlywheelFSM` boost logic, `inToleranceCount`, `AT_SPEED_LOOPS` — **removed** (spec uses simple overspeed check)
> - `TurretFSM` PID, hardstops, fault detection, slew limiting — **removed** (spec uses simple position tolerance)
> - `PitchFSM` fault detection — **removed** (spec uses simple position tolerance)
> - `PositionFSM` tracking validation, recovery, pose rejection, `OUT_OF_RANGE` state — **preserved per spec** (spec says "preserve existing PositionFSM behavior")

> [!WARNING]
> **Behavioral Changes**
> - Flywheel overspeed handling: current code allows `AT_SPEED` if within tolerance; spec explicitly assigns `RAMPING_UP` when `currentRPM > targetRPM + RPM_TOLERANCE`
> - Pitch/Turret alignment: current code uses PID/hardstops; spec uses simple `Math.abs(current - target) <= tolerance`
> - Launcher readiness: current code checks `positionFSM.OUT_OF_RANGE()`; spec does not include PositionFSM in readiness
> - Manual mode, firing/recovery logic, pitch compensation — **removed from LauncherFSM** (moved to MainTeleop or removed)

---

## Open Questions

> [!IMPORTANT]
> **1. Hardware Abstraction Layer**
> The spec shows low-level FSMs with `getFlywheelRPM()`, `getTargetRPM()`, `getPitchPosition()`, `getTurretPosition()` as private methods. The current code uses `HWMap`, `MotorWrapper`, `AxonServoModeWrapper`, `Pinpoint`. Should the refactored FSMs:
> - **Option A:** Keep constructor injection of `HWMap`/`Pinpoint`/hardware wrappers (current pattern)
> - **Option B:** Accept functional interfaces / lambdas for sensor reading and target lookup (more testable, matches spec style)

> [!IMPORTANT]
> **2. PitchFSM Position Tolerance**
> Current `PitchFSM.updateState()` immediately sets `state = ALIGNED` without checking position error. The spec requires `Math.abs(current - target) <= POS_TOLERANCE`. What tolerance value? (Spec example uses 5.0)

> [!IMPORTANT]
> **3. TurretFSM Position Tolerance**
> Current `TurretFSM` uses `TOLERANCE = 2` (degrees) in PID. Spec example uses `POS_TOLERANCE = 5.0`. Keep 2 or use 5?

> [!IMPORTANT]
> **4. Flywheel Zero-Speed Deadband**
> Current `STOPPED_RPM = 50`. Spec example uses `ZERO_RPM_DEADBAND = 5.0`. Which to use?

> [!IMPORTANT]
> **5. MainTeleop Integration**
> Spec shows minimal `MainTeleop.loop()` calling `launcherFSM.update()` and `isReadyToLaunch()`. Current `MainTeleOp` has extensive gamepad handling, manual mode, shot triggering, intake/transfer coordination. Should the refactoring:
> - **Option A:** Keep all current MainTeleop logic, just adapt to new LauncherFSM API
> - **Option B:** Simplify MainTeleop to match spec (move manual/firing logic elsewhere)

> [!IMPORTANT]
> **6. PositionFSM.getTargetRPM() etc. usage**
> Current `LauncherFSM` calls `positionFSM.getTargetRPM()`, `getHoodTarget()`, `getTurretTarget()`, `getPitchReductionFactor()`, `isTrackingValid()`, `OUT_OF_RANGE()`. Spec says `PositionFSM` supplies lookup data but readiness doesn't check it. Keep all getters? Remove `OUT_OF_RANGE()` from readiness?

---

## Proposed Changes

### 1. FlywheelFSM — [MODIFY] `FlywheelFSM.java`
**File:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Launcher/FlywheelFSM.java`

**Changes:**
- Rename enum: `SPINNING_UP` → `RAMPING_UP`, `AT_SPEED` → `MOVING_AT_SPEED`
- Remove: `vP`, `vI`, `vD`, `kS`, `kV`, `kA`, `BUFFER`, `ENABLE_BOOST`, `BOOST_ON_ERROR`, `BOOST_OFF_ERROR`, `BOOST_POWER`, `AT_SPEED_LOOPS`, `inToleranceCount`, `boostActive`
- Keep: `RPM_TOLERANCE`, `STOPPED_RPM` (rename to `ZERO_RPM_DEADBAND` or keep)
- Simplify `updateState()` to spec logic:
  1. If `|currentRPM| <= ZERO_RPM_DEADBAND` → `STOPPED`
  2. Else if `currentRPM > targetRPM + RPM_TOLERANCE` → `RAMPING_UP` (overspeed)
  3. Else if `|currentRPM - targetRPM| <= RPM_TOLERANCE` → `MOVING_AT_SPEED`
  4. Else → `RAMPING_UP`
- Remove velocity PID control (`flywheelMotor.setRPM()`) and boost logic
- Keep `setTargetRPM()`, `getTargetRPM()`, `getCurrentRPM()`, `AT_SPEED()` → rename to `isMovingAtSpeed()` or keep `AT_SPEED()` for compatibility
- Keep `MotorWrapper` for reading RPM, but motor output handled elsewhere or simplified

### 2. PitchFSM — [MODIFY] `PitchFSM.java`
**File:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Launcher/PitchFSM.java`

**Changes:**
- Replace enum: `{ALIGNING, ALIGNED, FAULTED}` → `{MOVING_TO_POS, AT_POS}`
- Remove: `FAULTED` state, `getFaultReason()`, fault logic
- Add: `POS_TOLERANCE` constant (configurable, default 5.0)
- Update `updateState()` to:
  - Read current position from `pitchServo`
  - `if (Math.abs(currentPosition - targetPosition) <= POS_TOLERANCE) state = AT_POS; else state = MOVING_TO_POS;`
- Keep `setTargetPosition()`, `getTargetPosition()`, `getCurrentPosition()`, `getEncoderAngle()`
- `ALIGNED()` → `isAtPos()` or keep `ALIGNED()` returning `state == AT_POS`
- Remove `FAULTED()`

### 3. TurretFSM — [MODIFY] `TurretFSM.java`
**File:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Launcher/TurretFSM.java`

**Changes:**
- Replace enum: `{ALIGNING, ALIGNED, FAULTED}` → `{MOVING_TO_POS, AT_POS}`
- Remove: PID controller, `ElapsedTime`, `loopTimer`, `lastPower`, `faultReason`, `limitedBy`, `checkFaults()`, `applyHardstops()`, `zoneCap()`, `fault()`, slew limiting, hardstops, `STOPPED_SPEED`, `POWER_CAP`, `MAX_ANGLE`, `MIN_ANGLE`, `TARGET_MARGIN`, `FAULT_MARGIN`, `SLOW_ZONE`, `MIN_SLOW_POWER`, `LOOKAHEAD_S`, `POWER_SLEW`, `MAX_SLEW_DT`
- Keep: `gearRatio`, `INVERT_MOTOR`, `TOLERANCE` (rename to `POS_TOLERANCE`)
- Simplify `updateState(boolean trackingValid)` to:
  - If `!trackingValid`: stop motor, set `MOVING_TO_POS`
  - Else: read position, `if (Math.abs(currentPos - target) <= POS_TOLERANCE) state = AT_POS; else state = MOVING_TO_POS;`
  - Simple motor power: `power = Range.clip(P * error, -POWER_CAP, POWER_CAP)` (or keep simple P control)
- Keep `setTargetAngle()`, `getTargetAngle()`, `getCurrentAngle()`, `minTarget()`, `maxTarget()`
- `ALIGNED()` → `isAtPos()` or keep `ALIGNED()`
- Remove `FAULTED()`, `getFaultReason()`

### 4. PositionFSM — [MODIFY] `PositionFSM.java`
**File:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Launcher/PositionFSM.java`

**Changes:**
- **Per spec: Preserve existing behavior** — do not remove tracking validation, recovery, pose rejection, `OUT_OF_RANGE` state
- Spec says: "Keep its current Pinpoint read and lookup-map update behavior. Do not introduce an invalid-position state or change how invalid position data is currently handled as part of this refactor."
- Remove: `State` enum (spec says no PositionFSM state) — but current code uses it for `OUT_OF_RANGE` tracking. **Decision: Keep enum but don't expose as FSM state per spec**
- Keep all existing lookup maps (`rpmMap`, `hoodMap`, `pitchReductionMap`), `buildMaps()`, `updateState()` logic
- Keep `isTrackingValid()`, `OUT_OF_RANGE()`, `getTargetRPM()`, `getHoodTarget()`, `getTurretTarget()`, `getPitchReductionFactor()`, `getDistance()`, `switchCell()`, `getTrackingStatus()`
- Spec shows `PositionFSM.update()` called before other subsystems — already done in current `LauncherFSM.updateState()`

### 5. LauncherFSM — [MODIFY] `LauncherFSM.java`
**File:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Launcher/LauncherFSM.java`

**Changes:**
- Remove high-level `State` enum `{OFF, AIMING, READY, FIRING, RECOVERING, FAULTED}`
- Remove: `state`, `stateTimer`, `enabled`, `manual`, `manualRPM`, `manualHood`, `manualTurret`, `lowestRPMThisShot`, `lastShotDip`, `baseHoodTarget`, `compensatedHoodTarget`, `pitchReductionFactor`, `flywheelError`, `SHOT_DROP_RPM`, `FIRE_TIMEOUT`, `MIN_RECOVER_TIME`, `PITCH_COMPENSATION_ERROR_THRESHOLD`
- Remove: `setEnabled()`, `toggleEnabled()`, `isEnabled()`, `setManual()`, `switchCell()`, `shotStarted()`, `getState()`, pitch compensation logic, firing/recovery logic
- Simplify `update()` to:
  ```java
  public void update() {
      positionFSM.updateState();
      flywheelFSM.updateState();
      pitchFSM.updateState();
      turretFSM.updateState();
  }
  ```
  - Note: Subsystems need targets. Current code sets targets in `LauncherFSM.updateState()`. Spec shows low-level FSMs get targets internally. **Decision: Keep target setting in LauncherFSM.update() or move to low-level FSMs?**
- `isReady()` → `isReadyToLaunch()`:
  ```java
  public boolean isReadyToLaunch() {
      return flywheelFSM.getState() == FlywheelFSM.State.MOVING_AT_SPEED
          && pitchFSM.getState() == PitchFSM.State.AT_POS
          && turretFSM.getState() == TurretFSM.State.AT_POS;
  }
  ```
- Keep `log()` but simplify to log subsystem states

### 6. MainTeleOp — [MODIFY] `MainTeleOp.java`
**File:** `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Core/MainTeleOp.java`

**Changes:**
- Adapt to new `LauncherFSM` API:
  - Remove `launcher.setEnabled(true)` → launcher always "enabled" (targets come from PositionFSM)
  - Remove `launcher.setManual()` calls — manual mode handled differently or removed
  - Remove `launcher.shotStarted()` — firing logic moved out
  - Remove `launcher.switchCell()` — if needed, call `positionFSM.switchCell()` directly
  - Replace `launcher.isReady()` with `launcher.isReadyToLaunch()`
  - Replace `launcher.flywheelFSM.getTargetRPM()` / `getCurrentRPM()` with direct access or keep
  - Update gamepad handling for manual control (if retained)

---

## Verification Plan

### Automated Tests
- [ ] Build project: `./gradlew :TeamCode:assembleDebug`
- [ ] Run existing unit tests: `./gradlew :TeamCode:test`
- [ ] Verify no compilation errors in modified files

### Manual Verification
- [ ] Deploy to robot hardware
- [ ] Verify flywheel spins up to target RPM and reports `MOVING_AT_SPEED` within tolerance
- [ ] Verify flywheel overspeed (> target + tolerance) reports `RAMPING_UP`, not `MOVING_AT_SPEED`
- [ ] Verify pitch moves to target position and reports `AT_POS` within tolerance
- [ ] Verify turret moves to target angle and reports `AT_POS` within tolerance
- [ ] Verify PositionFSM updates lookup maps correctly from Pinpoint
- [ ] Verify `LauncherFSM.isReadyToLaunch()` returns true only when all three subsystems report ready
- [ ] Verify MainTeleop gamepad controls still function (manual RPM/hood/turret, firing, intake/transfer)
- [ ] Check dashboard telemetry for all subsystem states

---

## Implementation Order

1. **FlywheelFSM** — Simplify state machine, remove boost/PID
2. **PitchFSM** — Replace enum, add position tolerance check
3. **TurretFSM** — Replace enum, remove PID/hardstops/faults, add position tolerance
4. **PositionFSM** — Remove State enum exposure (keep internal), verify lookup maps unchanged
5. **LauncherFSM** — Remove high-level states, simplify to coordinator, update readiness check
6. **MainTeleOp** — Adapt to new LauncherFSM API
7. **Integration test** — Build, deploy, verify on hardware
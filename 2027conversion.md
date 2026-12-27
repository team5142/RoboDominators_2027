# WPILib 2027 Conversion — Change Log for Review

Branch: `wpilib-2027-conversion`
Backup of the 2026 code: tag `wpilib-2026-final` and branch `backup/wpilib-2026-final` (do not rewrite these).

**Goal of this pass:** get a **drivetrain-only** robot running on **WPILib 2027 beta + SystemCore**, with the swerve drive on the CANivore. Vision, QuestNav, autos, LEDs and mechanisms are parked (not deleted) and come back one at a time later.

The work is in two commits:

| Commit | What it does | Built with |
|---|---|---|
| `bafc970` | Parks all non-drive code in `src/holding/` | WPILib 2026 (build + 7/7 tests passed) |
| `0eb0f2d` | Moves the drive-only robot to WPILib 2027 / SystemCore | WPILib 2027 beta (build + 7/7 tests passed, no warnings) |

---

## Part 1 — Parking non-drive code (`bafc970`)

Files were moved with `git mv`, so their history is kept. Nothing under `src/holding/` is compiled.

### Moved to `src/holding/main/java/frc/robot/...`
- `ElasticDashboard`
- `auto/` — BLine auto routine(s)
- `commands/drive/` — `AutoPilotToTargetCommand`, `SmartDriveToPosition`, `SnapToHeadingFixed`
- `commands/util/` — `LogCurrentPoseCommand`, `SetStartingPoseCommand`
- `route/` (4 files)
- `subsystems/` — `LEDSubsystem`, `ObjectVisionSubsystem`, `PoseEstimatorSubsystem`, `QuestNavSubsystem`, `TagVisionSubsystem`
- `pose/` (3 files), `vision/` (3 files)
- `util/LogSpaceMonitor`

### Moved to `src/holding/test/...`
- `BLineAutoRoutineTest`, `SmartDriveToPositionTest`, `PoseValidatorTest`, `QuestNavFusionTest`

### New files
- `src/holding/README.md` — what's parked, how to bring it back, and what each item needs first.
- `src/holding/main/java/frc/robot/ConstantsAutoPilot.java` — the `AutoPilotConstants` block cut out of `Constants`, with instructions for pasting it back.

### Edited
- **`Constants.java`** — removed the AutoPilot imports and the `AutoPilotConstants` class. A comment points to the parked copy.
- **`Robot.java`** — now a plain `TimedRobot`. It keeps the battery/brownout warnings, command logging hooks and mode logging. Removed: autos, QuestNav stream, Elastic, LogSpaceMonitor, and the watchdog reflection hack.
- **`RobotContainer.java`** — drive-only. It contains the gyro, `DriveSubsystem`, `DriveWithJoysticks` as the default command, the START button binding, the alliance update and the driver-disconnect alert.

---

## Part 2 — Moving to WPILib 2027 (`0eb0f2d`)

### Build / project files
| File | Change |
|---|---|
| `build.gradle` | Rebuilt from the 2027 template (plugin `org.wpilib.GradleRIO`, Java 25, SystemCore deploy to `/home/systemcore/deploy`). Kept our `ROBOT_MAIN_CLASS "frc.robot.Main"`, `deleteOldFiles = true`, and the build-timestamp block. |
| `settings.gradle`, `gradlew`, `gradlew.bat`, `gradle/wrapper/*` | Copied from the 2027 template (Gradle 9.4.1). |
| `.wpilib/wpilib_preferences.json` | `projectVersion` → `2027.1-1`, team 5142. |
| `.vscode/settings.json`, `.vscode/launch.json` | `edu.wpi.first` → `org.wpilib`; launch config from template. |

### Vendordeps
| Removed | Reason |
|---|---|
| AdvantageKit, Autopilot, BLine-Lib, PathplannerLib, photonlib, questnavlib | Not needed for drive-only, and most don't have 2027 builds yet. |
| `Phoenix6-26.1.0.json`, `WPILibNewCommands.json` | Replaced (below). |

| Added | Source |
|---|---|
| `CommandsV2.json` | From the 2027 WPILib install |
| `Phoenix6-frc2027.1-1-latest.json` (Phoenix 6 `27.0.0-beta-1`) | Downloaded from CTRE's maven |

### WPILib API renames (applied across `src/main` and `src/test`)
| 2026 | 2027 |
|---|---|
| `edu.wpi.first.*` | `org.wpilib.*` (e.g. `org.wpilib.math.util.MathUtil`, `org.wpilib.framework.TimedRobot`, `org.wpilib.command2.*`) |
| `Units.inchesToMeters` | `UnitConversions.inchesToMeters` (24 places in `Constants`) |
| `ChassisSpeeds` (`vxMetersPerSecond`…) | `ChassisVelocities` (`vx`, `vy`, `omega`) |
| `SwerveModuleState` (`speedMetersPerSecond`) | `SwerveModuleVelocity` (`velocity`) |
| `SwerveModulePosition.distanceMeters` | `.distance` |
| `Rotation2d.kZero` | `Rotation2d.ZERO` |
| `DriverStation.Alliance.Red/Blue` | Top-level `Alliance.RED/BLUE` |
| `DriverStation.getAlliance()` / `getLocation()` | `MatchState.getAlliance()` / `getLocation()` |
| `DriverStation.reportError/Warning` | `DriverStationErrors.reportError/Warning` |
| `SmartDashboard.put…` | `Telemetry.log(...)` (publishes to NetworkTables under `/Telemetry`) |
| `Logger.recordOutput` (AdvantageKit) | `Telemetry.log(...)` inside `SmartLogger` |
| `robotInit()` | Robot constructor |
| `disabledInit` / `autonomousInit` / `teleopInit` / `testInit` | `disabledStart` / `autonomousStart` / `teleopStart` / `utilityStart` (plus `simulationStart`) |
| Xbox `Button.kStart` | `Button.MENU` (buttons are now 0-indexed) |
| `RobotController.getInputCurrent()` | Removed in 2027 — our Battery/Current log line was dropped |

### Phoenix 6 (CTRE) changes — `TunerConstants.java`, `CommandSwerveDrivetrain.java`
- `SwerveDrivetrain<Drive, Steer, Encoder>` → `SwerveDrivetrain<TalonFX, TalonFX, CANcoder, Pigeon2>` (the Pigeon type is new), built with `Pigeon2::new`.
- `SwerveDrivetrainConstants` is now `SwerveDrivetrainConstants<Pigeon2Configuration>`, built with `.withNetwork(kCANBus).withPigeonType(PigeonArrangement.Pigeon2).withPigeonId(...).withPigeonConfigs(...)`.
- Motor arrangement for **both drive and steer**: `TalonFX_Integrated_KrakenX60` (confirmed: all Kraken X60).
- `new CANBus(name, ...)` → `new CANBus(CAN_BUS_NAME)` (one argument).
- SysId requests: `withVolts` → `withVoltage`.
- Operator perspective: `setOperatorPerspectiveForward(...)` → `setOperatorForwardDirection(Alliance)` / `setOperatorForwardDirectionCustom(Rotation2d)`; getter `getOperatorForwardDirection()`.
- Drivetrain state fields: `ModuleStates` → `ModuleVelocities`, `Speeds` → `Velocity`, plus new `RawHeading`.
- `CommandSwerveDrivetrain.periodic()` now uses `MatchState.getAlliance()` to set the forward direction. Removed the old blue/red perspective constants and an unused import.

### ⚠️ Field-coordinate flip (important to review)
In 2027 the field origin is at **field center** and **+X points toward the BLUE wall**. That means "downfield" is:
- **Blue:** 180°
- **Red:** 0°

This is the **opposite of 2026**. Without a fix, a blue robot would drive backwards on boot. What we added:
- **`DriveSubsystem.setHeadingToDownfield(Alliance)`** — sets the gyro heading and the operator forward direction together (red → 0°, blue → 180°).
- **`DriveSubsystem.setOperatorForwardDirectionCustom(...)`** override — logs the change and marks the perspective as applied.
- **`RobotContainer.setHeadingWhileDisabled()`** — called every loop from `periodic()`. While the robot is **disabled**, it calls `setHeadingToDownfield` whenever the alliance from the Driver Station changes. You only need to point the robot downfield and pick the alliance in the DS.
- **START (MENU) button** — re-runs `setHeadingToDownfield(robotState.getAlliance())` for a manual re-zero.

*Update (Part 3):* the downfield angle now lives in one place, `FieldUtil.downfieldAngle()`, and follows the switch `Constants.Field.USE_2026_FIELD_COORDINATES` (currently `false` = 2027). Confirmed against the WPILib 2027 changelog and CTRE 27, which gives blue 180° and red 0°.

### Other code edits
- **`RobotContainer.java`**
  - Xbox controller deadbands set to 0 (`setLeftX/LeftY/RightXDeadband(0.0)`). 2027 adds a default 0.1 deadband; without this we'd get two deadbands stacked. Only `DriveWithJoysticks`' `JOYSTICK_DEADBAND` (0.05) applies now.
  - Uses `driverController.isConnected()` for the disconnect alert.
  - Logs `Robot/IsRedAlliance` and `Robot/StationNumber` via `Telemetry`.
- **`Robot.java`** — `teleopStart` logs `driveSubsystem.getState().Pose`.
- **`RobotState.java`** — uses the new `Alliance`; defaults to `Alliance.BLUE`.
- **`SmartLogger.java`** — writes through `Telemetry.log` instead of AdvantageKit; comments updated.
- **`GyroSubsystem.java`** — `RobotBase.isAutonomous()`, `Telemetry`.
- **`DriveSubsystem.java`** — `ChassisVelocities` / `SwerveModuleVelocity`, `getKinematics().toChassisVelocities(getState().ModuleVelocities)`, `getOperatorForwardDirection()`.
- **`DriveWithJoysticks.java`, `FieldUtil.java`, `FieldUtilTest.java`, `Main.java`** — package/API renames only.

---

## Part 3 — QuestNav fusion back, in 2027 field coordinates (2026-12-27)

### QuestNav library (built ourselves)
- QuestNav has no published 2027 library yet. We built `questnavlib` **2027-1.0.0-dev** from their open pull request #251. Steps: generate the protobuf files (protoc 23.4 + QuickBuf 1.4 plugin), then build and install into `C:\Users\Public\wpilib\2027\maven`. `vendordeps/questnavlib.json` points at it.
- **It only exists on Jordan's laptop.** Other laptops can't build this code until QuestNav publishes a 2027 release, or until the same local build is repeated there. Swap in their official release when it comes out.
- The headset app stays on **2026-3.0.0-beta**. It works with the 2027 library.

### Code brought back from `src/holding`
- `QuestNavSubsystem`, `PoseEstimatorSubsystem`, `pose/QuestNavFusion`, `pose/PoseInitializer`, `QuestNavFusionTest`, ported to 2027 names.
- Removed until the autos return: the auto chooser, COMP_SEED (seed to the auto's start pose), the auto-change re-seed, and the Elastic Field widget. `PoseValidator` stays parked. Only **SHOP_RESUME** works now: at boot, the pose starts from the Quest's own tracking, and the Pigeon heading is set from the Quest.
- **The fused pose is `PoseEstimator/EstimatedPose`.** `Drive/Pose` is CTRE's wheels + Pigeon odometry and never sees QuestNav. It was the same in 2026.

### Field coordinates
- **One switch:** `Constants.Field.USE_2026_FIELD_COORDINATES`.
  - `true` = 2026: origin at the blue corner, +X toward red; downfield is blue 0°, red 180°.
  - `false` = 2027: origin at field center, +X toward blue; downfield is blue 180°, red 0°.
  - **Now `false`.**
- `FieldUtil.downfieldAngle()` is the only place that picks downfield. It's used by START, the boot heading, the pose estimator and CTRE's startup default. CTRE's own `setOperatorForwardDirection(Alliance)` only knows 2027.
- The QuestNav app always reports **2026** coordinates, using its own tag map on the headset. `QuestNavSubsystem` converts with a half-turn around the field center (`x → L/2 − x`, `y → W/2 − y`, heading + 180°) whenever the switch says 2027. Poses sent to the headset are converted back. `QuestNavFieldFrameTest` checks the math. The headset's web page keeps showing 2026 numbers; that's expected.
- When QuestNav releases a 2027 app that reports center-origin poses, set `QUEST_APP_USES_2026_FIELD_FRAME = false`.
- **AdvantageScope must match:** Preferences → Coordinate System → **"Center/Red (Systemcore)"** for 2027, or **Blue Wall** for 2026.

### Other edits
- START also turns the pose estimator to the new heading (`PoseEstimatorSubsystem.resetHeading`), so it doesn't read the Pigeon jump as the robot spinning.
- Once QuestNav has set the pose, an alliance change while disabled only flips stick-forward. It no longer overwrites the Pigeon heading.

### Tested on the robot (2026-12-27)
- In 2026 coordinates first, then in 2027. Drives correctly. Blue operator perspective 180°, field center reads (0, 0). EstimatedPose and the QuestNav ghost follow each other closely. The Quest finds its field position right away from AprilTags. Red 1 checked too: forward flips and the heading doesn't jump.

---

## Known open items / not yet done

### In person with the robot (in this order)
- [x] **Flash the SystemCore** to 2027.1.0-beta (`.llupdate` in `Downloads\2027-beta-setup`), set team 5142. *Done over the SystemCore's Wi-Fi (172.30.0.1). USB only worked afterward, with a USB-A to USB-C cable.*
- [x] **Install the CANivore package** on the SystemCore: http://robot.local → "Add Package" → `canivore-usb_1.18_systemcoreos_27.1.ipk`. Without it the CANivore will not work on the SystemCore. *It shows in the SystemCore's package manager, not as a home-screen card.*
- [x] **Flash all CTRE devices** with Phoenix Tuner X Preview: CANivore → **26.70.0.0** (its newest; there is no 27 for the CANivore), Krakens/CANcoders/Pigeon → **27.0.0.0**. *The bus went red whenever the CANivore powered up until we removed an extra terminator we had added after the 4th swerve module. Tuner then showed 17 devices (IDs 20–23 are last year's turret/flywheel motors, unused by this code).*
- [x] Deploy the code. *Done over USB, with internet on Wi-Fi at the same time.*

### Before competition
- [ ] Find out whether the SystemCore's built-in Wi-Fi network has to be turned off for competition, and how. We left it on as a backup connection during bring-up. The onboard gyro is unused (we use the Pigeon 2), so it needs nothing.
- [x] **Done 2026-12-27: the SystemCore now has a static `10.51.42.2`.** AdvantageScope is set to `10.51.42.2` and sees the robot. The QuestNav headset can take an automatic .200+ address again with no clash. Remaining: check FIRST's 2027 networking docs before the first event (below). *Background:* the SystemCore was at `10.51.42.200`. The radio's automatic (DHCP) range starts at .200, so whichever device asks first gets it; our code doesn't set it. The QuestNav headset used the same address in 2026. Before QuestNav comes back, give the SystemCore a fixed `10.51.42.2`. The QuestNav app looks for the robot there, and it avoids the clash. Set it on the SystemCore web page → Configure → Network Interface Configuration → ETH0 → Static (IP 10.51.42.2, netmask /24, gateway 10.51.42.1); keep USB plugged in as a backup when saving. Check FIRST's 2027 networking docs before the first event to confirm static 10.TE.AM.2 is still the recommended setup. The same page has the "Enable wlan0 access point" checkbox, which turns the SystemCore's own Wi-Fi on and off.
- [ ] CAN bus termination: measure yellow to green with power off. It should read about 60 Ω. Intermittent "CAN message is stale" warnings on random Talon FX IDs were seen on the first drive.

### Code / testing
- [x] **First test on blocks:** the wheels drive and steer properly, and the alliance flip works (Blue → 180°, Red → 0°, per the console).
- [x] The START (Menu) re-zero works, and so does a floor drive.
- [x] Safety checks: unplugging the controller stops the robot; unplugging the laptop from the radio disables it; enabling autonomous does nothing (no autos exist yet).
- [x] Power-cycle test: the code auto-starts and the heading is set while disabled (Red 1 → 0.0°).
- [x] Odometry: a measured 3.000 m straight drive was reported as 2.981 m (0.6% error, good).
- [ ] **Known issue, gyro drift on fast spins:** 1 slow turn = 0.2° error (good), but 5 turns = +20.4° and +21.2° (repeatable, about 4°/turn). Likely vibration or Pigeon mounting, not wheels: the Pigeon measures the frame directly. Accepted for now on this older robot. To check later: 5 *slow* turns. If that's good, tighten or re-mount the Pigeon (ID 14) and check whether the problem module shakes the frame when spinning.
- [x] **AdvantageKit Stage A (logging only)** — v27.0.0-beta-1. `Robot` now extends `LoggedRobot`, and `Telemetry.log` calls went back to `Logger.recordOutput`. Logs save to `/home/systemcore/logs` on the SystemCore (2026 was `/home/lvuser/logs`). Tested on the robot: it drives the same, live data shows in AdvantageScope, metadata shows RoboDominators_2027 / Osprey, and the .wpilog downloads.
  - AdvantageScope setup: Robot Address `10.51.42.2` (static, see above) or `robot.local`; Robot Log Path `/home/systemcore/logs`.
  - The lab internet couldn't download AdvantageKit, so we installed it from `maven_offline.zip` (in `Downloads\2027-beta-setup`) into `C:\Users\Public\wpilib\2027\maven`. Other laptops need the same zip or a good internet connection.
- [ ] AdvantageKit Stage B: the IO-layer retrofit, which enables replay and simulation. Decide with the students whether to wrap CTRE's `SwerveDrivetrain` or switch to AdvantageKit's swerve template.
- [x] Silenced the "Default teleopPeriodic() method... Override me!" console message with an empty `teleopPeriodic()` in `Robot.java`. Delete that method to get the reminder back.
- [ ] Simulator not run (it opens a GUI window).
- [x] `robotState.getRobotPose()` is now set by the pose estimator (it was stuck at (0, 0)).
- [ ] `FieldUtil.mirrorPoseForRed` and the poses in `Constants` (starting positions, hub, zones) are still in **2026 blue-corner-origin coordinates**. We kept them on purpose, and they need converting before any auto or vision work. Most will be replaced by the 2027 game's field data. In 2027, the red mirror is `(-x, -y, heading + 180°)`.
- [ ] QuestNav checks for the students: 5-turn spin (EstimatedPose holds heading, Drive/Pose drifts); unplug the headset while driving (smooth fallback to odometry); power cycle (pose comes back without START); push the robot while disabled, then enable (the estimate should return to the ghost). The last one tests whether the 2026 fusion "teleport gate" rejects the Quest's AprilTag jumps.
- [ ] Check which tag layout the headset uses (AprilTag tab). The default is **welded**; our field constants are **AndyMark**.
- [ ] `Constants.QuestNav`: the comment says the Quest is 11.88 in left, but the code uses 10.88. Measure and fix.
- [ ] COMP_SEED and `SetStartingPoseCommand` need 2027 starting positions.
- [ ] Parked code in `src/holding/` comes back one piece at a time. See `src/holding/README.md`.
- [ ] Vendordeps with no 2027 builds yet: PathPlanner, PhotonVision, AdvantageKit (Stage A uses the beta), BLine, Autopilot. QuestNav: our local build (see Part 3).

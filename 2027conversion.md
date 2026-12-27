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

## Known open items / not yet done

### In person with the robot (in this order)
- [x] **Flash the SystemCore** to 2027.1.0-beta (`.llupdate` in `Downloads\2027-beta-setup`), set team 5142. *Done over the SystemCore's Wi-Fi (172.30.0.1). USB only worked afterward, with a USB-A to USB-C cable.*
- [x] **Install the CANivore package** on the SystemCore: http://robot.local → "Add Package" → `canivore-usb_1.18_systemcoreos_27.1.ipk`. Without it the CANivore will not work on the SystemCore. *It shows in the SystemCore's package manager, not as a home-screen card.*
- [x] **Flash all CTRE devices** with Phoenix Tuner X Preview: CANivore → **26.70.0.0** (its newest; there is no 27 for the CANivore), Krakens/CANcoders/Pigeon → **27.0.0.0**. *The bus went red whenever the CANivore powered up until we removed an extra terminator we had added after the 4th swerve module. Tuner then showed 17 devices (IDs 20–23 are last year's turret/flywheel motors, unused by this code).*
- [x] Deploy the code. *Done over USB, with internet on Wi-Fi at the same time.*

### Before competition
- [ ] Find out whether the SystemCore's built-in Wi-Fi network has to be turned off for competition, and how. We left it on as a backup connection during bring-up. The onboard gyro is unused (we use the Pigeon 2), so it needs nothing.
- [ ] **IP conflict:** on the radio network the SystemCore is at `10.51.42.200`, the same address the QuestNav headset used in 2026. Change one of them before QuestNav comes back. Use `robot.local` (or `10.51.42.200`) in AdvantageScope. `10.51.42.2`, the old roboRIO address, has nothing on it.
- [ ] CAN bus termination: measure yellow to green with power off. It should read about 60 Ω. Intermittent "CAN message is stale" warnings on random Talon FX IDs were seen on the first drive.

### Code / testing
- [x] **First test on blocks:** the wheels drive and steer properly, and the alliance flip works (Blue → 180°, Red → 0°, per the console).
- [ ] Still to check: the START (Menu) re-zero, and a gentle drive on the floor.
- [x] **AdvantageKit Stage A (logging only)** — v27.0.0-beta-1. `Robot` now extends `LoggedRobot`, and `Telemetry.log` calls went back to `Logger.recordOutput`. Logs save to `/home/systemcore/logs` on the SystemCore (2026 was `/home/lvuser/logs`). Tested on the robot: it drives the same, live data shows in AdvantageScope, metadata shows RoboDominators_2027 / Osprey, and the .wpilog downloads.
  - AdvantageScope setup: Robot Address `10.51.42.200` (radio) or `robot.local`; Robot Log Path `/home/systemcore/logs`.
  - The lab internet couldn't download AdvantageKit, so we installed it from `maven_offline.zip` (in `Downloads\2027-beta-setup`) into `C:\Users\Public\wpilib\2027\maven`. Other laptops need the same zip or a good internet connection.
- [ ] AdvantageKit Stage B: the IO-layer retrofit, which enables replay and simulation. Decide with the students whether to wrap CTRE's `SwerveDrivetrain` or switch to AdvantageKit's swerve template.
- [x] Silenced the "Default teleopPeriodic() method... Override me!" console message with an empty `teleopPeriodic()` in `Robot.java`. Delete that method to get the reminder back.
- [ ] Simulator not run (it opens a GUI window).
- [ ] `DriveSubsystem` still logs `robotState.getRobotPose()`, which stays at (0, 0) until the pose estimator comes back.
- [ ] `FieldUtil` and the poses in `Constants` are still in **2026 blue-corner-origin coordinates**. We kept them on purpose, and they need converting before any auto or vision work.
- [ ] Parked code in `src/holding/` comes back one piece at a time. See `src/holding/README.md`.
- [ ] Vendordeps with no 2027 builds yet: PathPlanner, PhotonVision, QuestNav, AdvantageKit, BLine, Autopilot.

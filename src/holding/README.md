# Holding folder (parked code)

Code in this folder is **not compiled or deployed**. Gradle only builds `src/main/java`
and `src/test/java`, so anything under `src/holding` is skipped.

It was parked during the 2027 WPILib conversion so the first bring-up could be
drive-only (swerve drivetrain + Pigeon gyro + driver controller). Everything here
still uses 2026 APIs and libraries.

## How to bring something back

1. Move the file back to the same path under `src/main` (or `src/test`). The folders
   here mirror the real package folders, so `holding/main/java/frc/robot/X.java` goes
   to `main/java/frc/robot/X.java`. Use `git mv` so its history follows it.
2. Add back the vendordep it needs (list below), if that library has a 2027 build.
3. Port it to 2027 (package renames `edu.wpi.first.*` -> `org.wpilib.*`, logging, etc.).
4. Wire it back into `Robot` / `RobotContainer`. The full 2026 versions of those two
   files are at the git tag `wpilib-2026-final`, for reference.

## What is parked, and what it needs

| Code | Needs |
|---|---|
| `subsystems/pose/PoseValidator` (+ its test) | autos (checks the robot is at the auto start pose) |
| `subsystems/TagVisionSubsystem`, `subsystems/vision/*`, `ObjectVisionSubsystem` | PhotonVision (photonlib) |
| `auto/*` (BLine autos) | BLine-Lib, pose estimator |
| `commands/drive/SmartDriveToPosition`, `route/*` | PathPlannerLib, AutoPilot, pose estimator |
| `commands/drive/AutoPilotToTargetCommand`, `ConstantsAutoPilot.java` | AutoPilot |
| `commands/drive/SnapToHeadingFixed` | nothing extra (was unbound) |
| `commands/util/SetStartingPoseCommand`, `LogCurrentPoseCommand` | pose estimator, QuestNav |
| `subsystems/LEDSubsystem` | nothing extra |
| `ElasticDashboard`, `util/LogSpaceMonitor` | pose estimator, vision, QuestNav |
| Tests in `holding/test` | the code they test |

QuestNav, `PoseEstimatorSubsystem`, `QuestNavFusion` and `PoseInitializer` are back in
`src/main` (2026-12-27). Their auto-chooser hooks were removed and come back with the autos.

`ConstantsAutoPilot.java` is a block cut out of `Constants.java`, not a real class.
Paste it back inside `Constants` (instructions are at the top of that file).

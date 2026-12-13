# 2027 Repository Cleanup Checklist

This checklist tracks removal of 2026 experiments and obsolete supporting files while preserving useful test infrastructure. Complete cleanup in small, buildable commits. Do not combine cleanup with the QuestNav 3 migration or localization redesign.

## 1. Retire the unfinished web interfaces

- [x] Confirm the custom driver dashboard and touchscreen operator interface are no longer wanted.
- [x] Remove `src/main/deploy/dashboard/`.
- [x] Remove `src/main/deploy/operator/`.
- [x] Remove `TouchscreenInterface` and its `RobotContainer` wiring.
- [x] Remove NetworkTables publications used only by the custom web interfaces.
- [x] Remove camera-stream configuration used only by the custom web interfaces (none; QuestNav stream feeds Elastic).
- [x] Preserve AdvantageKit, AdvantageScope, SmartDashboard, Elastic, auto selection, and AutoPilot behavior.
- [x] Build, test, and commit this removal independently.

## 2. Delete unused deploy artifacts

- [ ] Confirm QuestNav 3 uses its headset-configured field layout.
- [x] Delete `src/main/deploy/example.txt`.
- [x] Delete `src/main/deploy/frc2025r2.fmap`.
- [ ] Delete `src/main/deploy/2026-rebuilt-andymark.json` after the QuestNav field-layout confirmation.
- [ ] Build and verify the expected roboRIO deploy contents.

## 3. Replace obsolete controls documentation

- [x] Delete or archive `docs/DriverControls.html`, which documents the 2026 robot.
- [ ] Replace the nearly empty `docs/CONTROLS.md` when the 2027 control scheme is ready.
- [ ] Keep one maintainable 2027 controls source instead of parallel hand-maintained formats.

## 4. Clean non-code files out of the Java source tree

- [x] Review `src/main/java/frc/robot/generated/Through360data - Sheet1.csv`. (deleted)
- [x] Review the generated controller JPG files. (deleted)
- [x] Review `src/main/java/frc/robot/generated/logFileSample.txt`. (deleted)
- [x] Decide whether `generate_controller_maps.py` remains useful. (deleted)
- [x] Move retained documentation tooling outside `src/main/java`; delete obsolete inputs and outputs.
- [x] Preserve `TunerConstants.java`.
- [x] Verify non-code source-tree files are not entering the robot JAR.

## 5. Replace 2026 PathPlanner assets with neutral tests

- [ ] Create a straight-translation test.
- [ ] Create a rotation test.
- [ ] Create a known-pose-seed test.
- [ ] Create a route-provider-to-AutoPilot handoff test.
- [ ] Create a Blue/Red alliance-flip regression test.
- [x] Confirm `PoseInitializer` no longer depends on a removed 2026 auto. (uses the BLine routine registry)
- [ ] Delete obsolete 2026 autos, paths, and the 2026 navgrid only after replacement coverage exists.

## 6. Audit obsolete vendordeps and copied vendor sources

- [x] Determine whether `Phoenix5-5.36.0.json` is still required. (removed)
- [x] Determine whether `libgrapplefrc2026.json` is still required. (removed)
- [x] Determine why `REVLib.json` and `REVLibJNI` remain in the CTRE-first codebase. (unused; removed)
- [x] Document why the copied sources under top-level `com/` were added. (2026 debugging copies; deleted)
- [x] Remove dependencies and workarounds one at a time, building and testing after each removal.

## 7. Remove Limelight support

- [ ] Complete basic QuestNav 3 validation before changing other localization inputs.
- [x] Remove `LimelightHelpers` and `LimelightCamera`.
- [x] Remove Limelight constants, stream setup, dashboard entries, and subsystem construction.
- [x] Remove Limelight-only fusion paths without starting PhotonVision localization work.
- [ ] Build, test degraded localization behavior, and commit independently.

## 8. Review small configuration artifacts

- [ ] Delete `.SysId/sysid.json` if WPILib does not use or regenerate the empty file.
- [ ] Retain `simgui-ds.json` if it supports the planned simulation workflow; otherwise delete it.
- [ ] Validate `docs/SYSID_SETUP.md` against current bindings and retain it if accurate.

## Recommended Order

1. Prove QuestNav 3 builds, communicates, and produces observable pose data.
2. Remove the custom web interfaces and their Java plumbing.
3. Delete stale deploy files and obsolete documentation.
4. Reorganize or delete generated controller assets.
5. Add neutral navigation tests, then remove 2026 PathPlanner assets.
6. Audit vendordeps and copied vendor sources.
7. Remove Limelight comprehensively.

## 9. Remove 2026 game-rule logic (done)

- [x] Delete `MatchPhaseTracker` (hub shifts, autofire strategy) and its `RobotState`, LED, and Elastic hooks.
- [x] Remove unused `Constants.Turret`, `TurretTargets`, and `PassTargets`.
- [x] Remove Phase/Hub/Singulator/Climber widgets and the Endgame tab from `elastic-layout.json`.
- [x] Keep 2026 field geometry, hub geometry, and starting poses while the team practices on the 2026 field.

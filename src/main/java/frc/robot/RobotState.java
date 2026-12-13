package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.util.SmartLogger;

// Global robot state tracker - coordinates subsystem states and robot intents
// Single source of truth for robot mode, navigation phase, and robot intents
public class RobotState {

  // Game state (FMS-driven)
  public enum Mode {
    DISABLED,
    ENABLED_TELEOP,
    ENABLED_AUTO,
    TEST
  }

  private Mode mode = Mode.DISABLED;
  private boolean enabled = false;
  private boolean sysIdMode = false;
  private boolean operatorDriveLockout = false;
  // When true: QuestNav is unreliable and pose-dependent commands are blocked.
  private boolean questNavEmergencyMode = false;
  private DriverStation.Alliance alliance = DriverStation.Alliance.Blue;

  // Navigation state (active - used by SmartDrive)
  public enum NavigationPhase {
    NONE,           // Not navigating
    FAST_APPROACH,  // PathPlanner pathfinding
    PRECISION_PATH, // AutoPilot precision
    LOCKED          // Navigation complete, wheels locked
  }

  private NavigationPhase navigationPhase = NavigationPhase.NONE;

  // Field position
  private Pose2d robotPose = new Pose2d();

  public void setNavigationPhase(NavigationPhase navPhase) {
    if (this.navigationPhase == navPhase) {
      return;
    }
    this.navigationPhase = navPhase;
    SmartLogger.logReplay("RobotState/NavigationPhase", navPhase.toString());
  }

  public NavigationPhase getNavigationPhase() { return navigationPhase; }

  public void setRobotPose(Pose2d pose) { this.robotPose = pose; }
  public Pose2d getRobotPose() { return robotPose; }

  public void setMode(Mode mode) {
    if (this.mode == mode) {
      return;
    }
    this.mode = mode;
    SmartLogger.logReplay("RobotState/Mode", mode.toString());
  }

  public Mode getMode() { return mode; }

  public void setAlliance(DriverStation.Alliance alliance) {
    if (this.alliance == alliance) {
      return;
    }
    this.alliance = alliance;
    SmartLogger.logReplay("RobotState/Alliance", alliance.toString());
  }

  public DriverStation.Alliance getAlliance() { return alliance; }

  public void setEnabled(boolean enabled) {
    this.enabled = enabled;
    SmartLogger.logReplay("RobotState/Enabled", enabled);
  }

  public boolean isEnabled() { return enabled; }

  public void setSysIdMode(boolean sysIdMode) {
    this.sysIdMode = sysIdMode;
    SmartLogger.logConsole(
        "SysId mode " + (sysIdMode ? "enabled - vision updates disabled" : "disabled"),
        "SysId Mode");
  }

  public boolean isSysIdMode() { return sysIdMode; }

  public boolean isQuestNavEmergencyMode() { return questNavEmergencyMode; }

  public void setQuestNavEmergencyMode(boolean active) {
    questNavEmergencyMode = active;
    SmartLogger.logConsole(
        "QuestNav emergency mode " + (active ? "ACTIVE - pose commands blocked" : "cleared"),
        "Emergency");
  }

  public boolean isOperatorDriveLockout() {
    return operatorDriveLockout;
  }

  public void setOperatorDriveLockout(boolean operatorDriveLockout) {
    if (this.operatorDriveLockout == operatorDriveLockout) {
      return;
    }
    this.operatorDriveLockout = operatorDriveLockout;
    SmartLogger.logReplay("RobotState/OperatorDriveLockout", operatorDriveLockout);
  }
}

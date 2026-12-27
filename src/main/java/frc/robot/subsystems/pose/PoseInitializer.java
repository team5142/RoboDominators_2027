package frc.robot.subsystems.pose;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;
import frc.robot.subsystems.QuestNavSubsystem;
import frc.robot.util.SmartLogger;
import org.littletonrobotics.junction.Logger;

/*
 * Decides when the pose estimator has a trustworthy starting pose.
 *
 * 2027 BRING-UP NOTE: the autos and the auto chooser are still parked in src/holding,
 * so only SHOP_RESUME is available here: if QuestNav is already tracking a sane pose,
 * the robot starts from it. In 2026 there was also COMP_SEED, which seeded QuestNav to
 * the selected auto's starting pose when the FMS was attached. That comes back with the
 * autos - see this file at the git tag wpilib-2026-final.
 */
public class PoseInitializer {

  public enum InitializationState {
    WAITING,        // Not yet initialized
    INITIALIZED,    // Successfully initialized (either mode)
    FALLBACK_USED   // Fallback used (not currently implemented)
  }

  public static class InitResult {
    public final Pose2d pose;
    public final boolean shouldSeedQuest;
    public final String reason;

    public InitResult(Pose2d pose, boolean shouldSeedQuest, String reason) {
      this.pose = pose;
      this.shouldSeedQuest = shouldSeedQuest;
      this.reason = reason;
    }
  }

  private final QuestNavSubsystem questNavSubsystem;
  private final Timer initWaitTimer = new Timer();

  private InitializationState initState = InitializationState.WAITING;
  private boolean noPoseWarningShown = false;

  private static final double MAX_SANE_POSE_MAGNITUDE = 100.0; // Sanity check for unanchored poses

  public PoseInitializer(QuestNavSubsystem questNavSubsystem) {
    this.questNavSubsystem = questNavSubsystem;
    initWaitTimer.start();
  }

  public void updateReadiness() {
    boolean hasQuestNavPose = questNavSubsystem.getRobotPose().isPresent();
    Logger.recordOutput("PoseEstimator/Readiness/QuestNav", hasQuestNavPose);
    Logger.recordOutput("PoseEstimator/Readiness/ReadyToEnable", hasQuestNavPose);
  }

  public InitResult attemptInitialization() {
    // SHOP_RESUME: if Quest is already tracking a sane pose, resume from it.
    Pose2d questNavPose = questNavSubsystem.getRobotPose().orElse(null);
    if (questNavPose != null && isSanePose(questNavPose)) {
      initState = InitializationState.INITIALIZED;
      Logger.recordOutput("PoseEstimator/InitWaitSeconds", initWaitTimer.get());
      Logger.recordOutput("PoseEstimator/InitializedViaQuestNav", true);
      Logger.recordOutput("PoseEstimator/InitMode", "SHOP_RESUME");
      SmartLogger.logConsole("SHOP_RESUME: starting from QuestNav pose " + SmartLogger.formatPose(questNavPose), "Pose");
      return new InitResult(questNavPose, false, "SHOP_RESUME: Quest existing tracking");
    }

    if (!noPoseWarningShown) {
      SmartLogger.logConsoleError("Cannot initialize pose yet: QuestNav has no pose (not tracking?)");
      Logger.recordOutput("PoseEstimator/NoPoseWarningShown", true);
      noPoseWarningShown = true;
    }

    return null;
  }

  // Rejects NaN/Inf and absurdly large values (>100m suggests a Quest error)
  private boolean isSanePose(Pose2d pose) {
    double x = pose.getX();
    double y = pose.getY();
    double theta = pose.getRotation().getRadians();

    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(theta)) {
      Logger.recordOutput("PoseInitializer/InsanePose", "NaN/Inf detected");
      return false;
    }

    double magnitude = Math.hypot(x, y);
    if (magnitude > MAX_SANE_POSE_MAGNITUDE) {
      Logger.recordOutput("PoseInitializer/InsanePose",
          String.format("Magnitude too large: %.2fm", magnitude));
      return false;
    }

    return true;
  }

  public boolean isInitialized() {
    return initState == InitializationState.INITIALIZED ||
           initState == InitializationState.FALLBACK_USED;
  }

  public InitializationState getInitState() {
    return initState;
  }

  public void setInitState(InitializationState state) {
    this.initState = state;
  }

  public double getWaitTime() {
    return initWaitTimer.get();
  }
}

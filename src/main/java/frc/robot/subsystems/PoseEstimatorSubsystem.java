package frc.robot.subsystems;

import static frc.robot.Constants.Vision.*;

import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.command2.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.subsystems.pose.PoseInitializer;
import frc.robot.subsystems.pose.QuestNavFusion;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Timer;
import frc.robot.Constants;
import frc.robot.util.FieldUtil;
import frc.robot.util.SmartLogger;

/*
 * Fuses wheel odometry + QuestNav into one best-guess robot pose
 * ("PoseEstimator/EstimatedPose" in AdvantageScope).
 *
 * This is a SEPARATE estimator from CTRE's built-in odometry ("Drive/Pose"), so
 * Drive/Pose never shows QuestNav corrections - it is wheels + Pigeon only.
 *
 * Two modes: COMP_SEED (match) vs SHOP_RESUME (practice). During the 2027 bring-up
 * only SHOP_RESUME is available - see PoseInitializer. The auto chooser, auto-start
 * preview and the Elastic "Field" widget come back with the autos and dashboard.
 */
public class PoseEstimatorSubsystem extends SubsystemBase {
  
  private final SwerveDrivePoseEstimator poseEstimator;
  
  private final RobotState robotState;
  private final DriveSubsystem driveSubsystem;
  private final QuestNavSubsystem questNavSubsystem;
  
  private final PoseInitializer initializer;
  private final QuestNavFusion questNavFusion;
  
  private boolean hasEverBeenEnabled = false;
  private RobotState.Mode lastMode = RobotState.Mode.DISABLED;
  private Pose2d lastPose = new Pose2d();
  
  private int logCounter = 0;
  private static final int LOG_SKIP_CYCLES = 4;
  // Incremented every time the pose is hard-reset. Consumers can watch this to invalidate cached state.
  private int seedGeneration = 0;

  private double lastUpdateTime = 0.0;
  private double lastQuestNavFusionTime = 0.0;
  private double lastQuestNavMeasurementTimestamp = 0.0;

  private boolean lastTrackingState = false;
  
  private Constants.QuestNav.InitMode currentInitMode = null;

  private int initAttempts = 0;
  private static final int MAX_INIT_ATTEMPTS = 250; // 5 seconds @ 50Hz
  private boolean initTimeoutLogged = false; // suppress repeated timeout spam

  public PoseEstimatorSubsystem(
      DriveSubsystem driveSubsystem,
      RobotState robotState,
      QuestNavSubsystem questNavSubsystem) {
    
    this.driveSubsystem = driveSubsystem;
    this.robotState = robotState;
    this.questNavSubsystem = questNavSubsystem;

    poseEstimator = new SwerveDrivePoseEstimator(
        driveSubsystem.getKinematics(),
        driveSubsystem.getGyroRotation(),
        driveSubsystem.getModulePositions(),
        new Pose2d(),
        VecBuilder.fill(ODOMETRY_STD_DEVS[0], ODOMETRY_STD_DEVS[1], ODOMETRY_STD_DEVS[2]),
        VecBuilder.fill(PHOTON_MULTI_TAG_STD_DEVS[0], PHOTON_MULTI_TAG_STD_DEVS[1], PHOTON_MULTI_TAG_STD_DEVS[2]));

    this.questNavFusion = new QuestNavFusion(questNavSubsystem, driveSubsystem, poseEstimator, this);
    this.initializer = new PoseInitializer(questNavSubsystem);
    
    SmartLogger.logConsole("PoseEstimatorSubsystem initialized", "Pose");
  }

  public void addVisionMeasurement(Pose2d visionPose, double timestampSeconds, int tagCount) {
    addVisionMeasurement(visionPose, timestampSeconds, tagCount, "unknown");
  }

  public void addVisionMeasurement(Pose2d visionPose, double timestampSeconds, int tagCount, String cameraName) {
    // Seeing more tags at once gives a much better pose, so trust multi-tag results more
    Matrix<N3, N1> stdDevs;

    if (tagCount >= MIN_TAG_COUNT_FOR_MULTI) {
      stdDevs = VecBuilder.fill(
          PHOTON_MULTI_TAG_STD_DEVS[0],
          PHOTON_MULTI_TAG_STD_DEVS[1],
          PHOTON_MULTI_TAG_STD_DEVS[2]);
      Logger.recordOutput("PoseEstimator/VisionType", "MultiTag");
    } else {
      stdDevs = VecBuilder.fill(
          PHOTON_SINGLE_TAG_STD_DEVS[0],
          PHOTON_SINGLE_TAG_STD_DEVS[1],
          PHOTON_SINGLE_TAG_STD_DEVS[2]);
      Logger.recordOutput("PoseEstimator/VisionType", "SingleTag");
    }

    poseEstimator.addVisionMeasurement(visionPose, timestampSeconds, stdDevs);
    lastUpdateTime = Timer.getTimestamp();

    Logger.recordOutput("PoseEstimator/VisionMeasurement", visionPose);
    Logger.recordOutput("PoseEstimator/VisionTagCount", tagCount);
    Logger.recordOutput("PoseEstimator/VisionCamera", cameraName);
    Logger.recordOutput("PoseEstimator/VisionStdDevXY", stdDevs.get(0, 0));
    Logger.recordOutput("PoseEstimator/VisionStdDevTheta", stdDevs.get(2, 0));
  }

  public Pose2d getEstimatedPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public void resetPose(Pose2d pose, Rotation2d gyroAngle, SwerveModulePosition[] modulePositions) {
    seedGeneration++;
    poseEstimator.resetPosition(gyroAngle, modulePositions, pose);
    questNavFusion.notifyEstimatorReset();
    
    if (!initializer.isInitialized()) {
      initializer.setInitState(PoseInitializer.InitializationState.INITIALIZED);
      Logger.recordOutput("PoseEstimator/InitializedManually", true);
    }
    
    Logger.recordOutput("PoseEstimator/PoseReset", pose);
  }

  // SHOP-ONLY: Seeds robot pose and QuestNav to a known field position.
  // Only call from SetStartingPoseCommand - call gyro.setHeading() BEFORE calling this.
  public void manualCompSeed(Pose2d pose, Rotation2d gyroAngleNow) {
    // Defensive check: QuestNav must be tracking (SetStartingPoseCommand should prevent this)
    if (!questNavSubsystem.isTracking()) {
      SmartLogger.logConsoleError("[manualCompSeed] REJECTED: QuestNav not tracking!");
      Logger.recordOutput("PoseEstimator/ManualCompSeed/Failed", "QuestNav not tracking");
      return;
    }
    
    // Defensive check: Null pose guard
    if (pose == null || gyroAngleNow == null) {
      SmartLogger.logConsoleError("[manualCompSeed] REJECTED: Null pose or gyro angle!");
      Logger.recordOutput("PoseEstimator/ManualCompSeed/Failed", "Null parameters");
      return;
    }
    
    SmartLogger.logConsole("=== MANUAL COMP_SEED ===", "Pose");
    SmartLogger.logConsole("Target pose: " + SmartLogger.formatPose(pose), "Pose");
    SmartLogger.logConsole("Gyro angle: " + String.format("%.1f deg", gyroAngleNow.getDegrees()), "Pose");
    
    // Diagnostic: Warn if gyro angle doesn't match pose rotation (suggests timing issue)
    double angleDiff = Math.abs(gyroAngleNow.minus(pose.getRotation()).getDegrees());
    if (angleDiff > 5.0) {
      SmartLogger.logConsoleError(String.format(
          "[manualCompSeed] WARNING: Gyro angle (%.1f deg) differs from pose rotation (%.1f deg) by %.1f deg",
          gyroAngleNow.getDegrees(), pose.getRotation().getDegrees(), angleDiff));
      Logger.recordOutput("PoseEstimator/ManualCompSeed/AngleMismatch", angleDiff);
    }
    
    // Use confirmed gyro angle (not pose rotation) - must match what gyro.setHeading() set
    poseEstimator.resetPosition(
        gyroAngleNow,
        driveSubsystem.getModulePositions(),
        pose);
    SmartLogger.logConsole("Pose estimator reset", "Pose");
    
    // Seed QuestNav to match field frame
    questNavSubsystem.seedToPose(pose);
    SmartLogger.logConsole("QuestNav seeded", "Pose");
    
    // Configure QuestNavFusion for COMP_SEED validation
    questNavFusion.setValidationMode(Constants.QuestNav.InitMode.COMP_SEED);
    questNavFusion.onManualSeed(pose);
    currentInitMode = Constants.QuestNav.InitMode.COMP_SEED;
    SmartLogger.logConsole("Validation configured: COMP_SEED", "Pose");
    
    // Mark as initialized (prevent PoseInitializer from re-initing)
    initializer.setInitState(PoseInitializer.InitializationState.INITIALIZED);
    SmartLogger.logConsole("Initialization state set", "Pose");
    
    // Consolidated logging (avoid duplicates)
    Logger.recordOutput("PoseEstimator/ManualCompSeed/Success", true);
    Logger.recordOutput("PoseEstimator/ManualCompSeed/Pose", pose);
    Logger.recordOutput("PoseEstimator/ManualCompSeed/GyroAngle", gyroAngleNow.getDegrees());
    Logger.recordOutput("PoseEstimator/InitMode", "COMP_SEED"); // Single source
    Logger.recordOutput("QuestNav/Seeded", true); // Single source
    
    // Verify
    Pose2d actualPose = getEstimatedPose();
    double actualGyro = driveSubsystem.getGyroRotation().getDegrees();
    SmartLogger.logConsole("Actual pose: " + SmartLogger.formatPose(actualPose), "Pose");
    SmartLogger.logConsole("Actual gyro: " + String.format("%.1f deg", actualGyro), "Pose");
    SmartLogger.logConsole("========================", "Pose");
    
    Logger.recordOutput("PoseEstimator/ManualCompSeed/VerifyPose", actualPose);
    Logger.recordOutput("PoseEstimator/ManualCompSeed/VerifyGyro", actualGyro);
    seedGeneration++;
  }

  public int getSeedGeneration() { return seedGeneration; }

  public PoseInitializer.InitializationState getInitializationState() {
    return initializer.getInitState();
  }

  public boolean isInitialized() {
    return initializer.isInitialized();
  }

  // Called at teleopInit to re-seed gyro and field perspective from auto end pose.
  // Without this, field orientation is stale if auto ended at a different heading.
  public void onTeleopInit() {
    Pose2d currentPose = getEstimatedPose();
    Rotation2d heading = currentPose.getRotation();
    driveSubsystem.setGyroHeading(heading);
    driveSubsystem.setOperatorForwardDirectionCustom(getDriverDownfieldAngle());
    Logger.recordOutput("Transition/TeleopInitPose", currentPose);
    Logger.recordOutput("Transition/TeleopInitHeadingDeg", heading.getDegrees());
    SmartLogger.logConsole("Teleop init: gyro seeded to " + String.format("%.1f", heading.getDegrees())
        + " deg, perspective=" + String.format("%.1f", getDriverDownfieldAngle().getDegrees()) + " deg", "Pose");
  }

  public PoseInitializer getPoseInitializer() {
    return initializer;
  }

  @Override
  public void periodic() {
    if (robotState.isSysIdMode()) {
      Logger.recordOutput("PoseEstimator/SysIdMode", true);
      return;
    }
    
    logCounter++;
    poseEstimator.update(driveSubsystem.getGyroRotation(), driveSubsystem.getModulePositions());
    
    if (robotState.getMode() == RobotState.Mode.DISABLED) {
      // 5Hz is enough for the readiness display
      if (logCounter % 10 == 0) {
        initializer.updateReadiness();
      }
    }
    
    if (!initializer.isInitialized()) {
      initAttempts++;
      
      PoseInitializer.InitResult initResult = initializer.attemptInitialization();
      
      if (initResult != null && initResult.pose != null) {
        // SUCCESS: Reset counter and allow timeout message to fire again if Quest drops later
        initAttempts = 0;
        initTimeoutLogged = false;
        
        resetPose(initResult.pose, driveSubsystem.getGyroRotation(), driveSubsystem.getModulePositions());
        
        if (initResult.shouldSeedQuest) {
          // COMP_SEED mode (match/competition)
          questNavSubsystem.seedToPose(initResult.pose);
          questNavFusion.setExpectedSeedPose(initResult.pose);
          questNavFusion.setValidationMode(Constants.QuestNav.InitMode.COMP_SEED);
          questNavFusion.onManualSeed(initResult.pose);
          currentInitMode = Constants.QuestNav.InitMode.COMP_SEED;

          // Set driver perspective: always downfield (see FieldUtil.downfieldAngle)
          driveSubsystem.setOperatorForwardDirectionCustom(getDriverDownfieldAngle());

          SmartLogger.logConsole("COMP_SEED: Quest seeded to " + SmartLogger.formatPose(initResult.pose), "Pose");
          Logger.recordOutput("PoseEstimator/InitMode", "COMP_SEED");
          Logger.recordOutput("QuestNav/Seeded", true);
        } else {
          // SHOP_RESUME mode (practice/testing)
          questNavSubsystem.enterResumeMode();
          questNavFusion.setExpectedSeedPose(null);
          questNavFusion.setValidationMode(Constants.QuestNav.InitMode.SHOP_RESUME);
          questNavFusion.onShopResumeInit();
          currentInitMode = Constants.QuestNav.InitMode.SHOP_RESUME;

          // Seed the Pigeon to Quest's reported heading so CTRE field-centric math is correct.
          // Quest SLAM heading = actual physical robot heading (unanchored but self-consistent).
          // After seeding, perspective = downfield for our alliance, so pushing the stick
          // forward drives away from our driver station.
          Rotation2d questHeading = initResult.pose.getRotation();
          Rotation2d downfield = getDriverDownfieldAngle();
          driveSubsystem.setGyroHeading(questHeading);
          driveSubsystem.setOperatorForwardDirectionCustom(downfield);
          resetPose(initResult.pose, questHeading, driveSubsystem.getModulePositions());

          SmartLogger.logConsole("SHOP_RESUME: questHeading=" + String.format("%.1f", questHeading.getDegrees())
              + " perspective=" + String.format("%.1f", downfield.getDegrees()), "Pose");
          Logger.recordOutput("PoseEstimator/InitMode", "SHOP_RESUME");
          Logger.recordOutput("QuestNav/Seeded", false);
        }
        
        Logger.recordOutput("PoseEstimator/InitReason", initResult.reason);
        SmartLogger.logConsole("Init reason: " + initResult.reason, "Pose");
        
      } else if (initAttempts >= MAX_INIT_ATTEMPTS) {
        // Log once per timeout event — silent until Quest reconnects and init succeeds
        if (!initTimeoutLogged) {
          initTimeoutLogged = true;
          SmartLogger.logConsoleError("========== INITIALIZATION TIMEOUT ==========");
          SmartLogger.logConsoleError("Waited 5 seconds, no valid pose found!");
          SmartLogger.logConsoleError("Diagnostics:");
          SmartLogger.logConsoleError("  FMS attached: " + org.wpilib.driverstation.RobotState.isFMSAttached());
          SmartLogger.logConsoleError("  Quest tracking: " + questNavSubsystem.isTracking());
          SmartLogger.logConsoleError("  Quest has pose: " + questNavSubsystem.getRobotPose().isPresent());
          
          if (questNavSubsystem.getRobotPose().isPresent()) {
            Pose2d questPose = questNavSubsystem.getRobotPose().get();
            SmartLogger.logConsoleError("  Quest pose: " + SmartLogger.formatPose(questPose));
          }
          
          SmartLogger.logConsoleError("============================================");
        }
        
        // Reset counter so we keep retrying, but don't print again
        initAttempts = 0;
      }
    }
    
    // Only fuse QuestNav while enabled - Quest pose can drift during disabled and would corrupt odometry
    if (initializer.isInitialized() && robotState.getMode() != RobotState.Mode.DISABLED) {
      questNavFusion.processFrames(); // Will skip if paused
    }
    
    Pose2d currentPose = getEstimatedPose();
    robotState.setRobotPose(currentPose);
    
    
    double poseChange = currentPose.getTranslation().getDistance(lastPose.getTranslation());
    lastPose = currentPose;
    
    Logger.recordOutput("PoseEstimator/EstimatedPose", currentPose);
    Logger.recordOutput("PoseEstimator/InitState", initializer.getInitState().toString());
    Logger.recordOutput("PoseEstimator/CurrentInitMode", currentInitMode != null ? currentInitMode.toString() : "NONE");

    if (logCounter % (LOG_SKIP_CYCLES + 1) == 0) {
      Logger.recordOutput("PoseEstimator/PoseChangeMeters", poseChange);
      Logger.recordOutput("PoseEstimator/InitWaitTime", initializer.getWaitTime());
    }
    
    RobotState.Mode currentMode = robotState.getMode();
    if (currentMode != lastMode) {
      onModeChange(lastMode, currentMode);
      lastMode = currentMode;
    }
    
    boolean currentTracking = questNavSubsystem.isTracking();
    if (!currentTracking && lastTrackingState) {
      questNavFusion.notifyTrackingLost();
      SmartLogger.logConsoleError("QuestNav tracking lost - entering UNVALIDATED state");
    } else if (currentTracking && !lastTrackingState) {
      questNavFusion.notifyTrackingRegained();
      SmartLogger.logConsole("QuestNav tracking regained - starting revalidation", "Pose");
    }
    lastTrackingState = currentTracking;
  }
  
  public double getTimeSinceLastUpdate() {
    return Timer.getTimestamp() - lastUpdateTime;
  }

  public double getLastQuestNavMeasurementTimestamp() {
    return lastQuestNavMeasurementTimestamp;
  }

  public double getTimeSinceLastQuestNavFusion() {
    return Timer.getTimestamp() - lastQuestNavFusionTime;
  }

  public void notifyQuestNavFusionOccurred(double measurementTimestamp) {
    lastQuestNavFusionTime = org.wpilib.system.Timer.getTimestamp();
    lastQuestNavMeasurementTimestamp = measurementTimestamp;
    lastUpdateTime = lastQuestNavFusionTime;
    
    Logger.recordOutput("PoseEstimator/QuestNav/LastFusionTime", lastQuestNavFusionTime);
    Logger.recordOutput("PoseEstimator/QuestNav/LastMeasurementTimestamp", lastQuestNavMeasurementTimestamp);
    
    double measurementAge = lastQuestNavFusionTime - lastQuestNavMeasurementTimestamp;
    Logger.recordOutput("PoseEstimator/QuestNav/MeasurementAgeAtFusion", measurementAge);
  }
  
  private void onModeChange(RobotState.Mode from, RobotState.Mode to) {
    if (to == RobotState.Mode.ENABLED_AUTO) {
      SmartLogger.logConsole("=== AUTO ENABLED ===", "Pose");
      hasEverBeenEnabled = true;
    }
    
    if (from == RobotState.Mode.ENABLED_AUTO && to == RobotState.Mode.ENABLED_TELEOP) {
      SmartLogger.logConsole("=== AUTO TO TELEOP TRANSITION ===", "Pose");
      SmartLogger.logConsole("Keeping pose from auto", "Pose");
      
      Pose2d currentPose = getEstimatedPose();
      SmartLogger.logConsole("Current pose: " + SmartLogger.formatPose(currentPose), "Pose");
      SmartLogger.logConsole("Current heading: " + String.format("%.1f deg", currentPose.getRotation().getDegrees()), "Pose");
      
      driveSubsystem.setOperatorForwardDirectionCustom(currentPose.getRotation());
      
      Logger.recordOutput("PoseEstimator/AutoToTeleopTransition", true);
      Logger.recordOutput("PoseEstimator/TransitionPose", currentPose);
    }
    
    if (to == RobotState.Mode.ENABLED_TELEOP && !hasEverBeenEnabled) {
      SmartLogger.logConsole("=== TELEOP ENABLED (First Enable) ===", "Pose");
      hasEverBeenEnabled = true;
      
      if (!initializer.isInitialized()) {
        SmartLogger.logConsoleError("WARNING: Enabled in teleop without pose!");
        SmartLogger.logConsoleError("Robot needs QuestNav or manual pose set");
      }
    }
  }
  
  public void setInitializedViaVision() {
    if (!initializer.isInitialized()) {
      initializer.setInitState(PoseInitializer.InitializationState.INITIALIZED);
      Logger.recordOutput("PoseEstimator/InitializedViaMultiTagVision", true);
    }
  }
  
  public boolean forceAcceptQuestNavPose() {
    return questNavFusion.forceAcceptMeasurement();
  }

  // The downfield direction for our alliance (see FieldUtil.downfieldAngle).
  private Rotation2d getDriverDownfieldAngle() {
    return FieldUtil.downfieldAngle(robotState.getAlliance());
  }

  /*
   * Turns the estimated pose to a new heading without moving it. Call this right after
   * changing the Pigeon heading (like the START button does). Without it, the estimator
   * would see the Pigeon suddenly jump and think the robot spun in place.
   */
  public void resetHeading(Rotation2d heading) {
    Pose2d current = getEstimatedPose();
    resetPose(new Pose2d(current.getTranslation(), heading), heading, driveSubsystem.getModulePositions());
  }
}

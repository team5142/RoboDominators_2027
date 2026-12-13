package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.signals.*;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.SteerFeedbackType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.*;
import com.therekrab.autopilot.APConstraints;
import com.therekrab.autopilot.APProfile;
import com.therekrab.autopilot.Autopilot;

public final class Constants {
  private Constants() {}

  public static final int TEAM_NUMBER = 5142;
  public static final int DRIVER_CONTROLLER_PORT   = 0;
  public static final int OPERATOR_CONTROLLER_PORT = 1; // Operator USB slot, one above driver
  public static final int BLINKIN_PWM_PORT = 0; // Change to your actual PWM port

  // Swerve drivetrain hardware config and PID tuning
  public static final class Swerve {
    // Robot dimensions (from Tuner X)
    public static final double TRACK_WIDTH_METERS = Units.inchesToMeters(19.5);
    public static final double WHEEL_BASE_METERS = Units.inchesToMeters(19.5);
    public static final double WHEEL_RADIUS_METERS = Units.inchesToMeters(2.0);

    // Max speeds
    public static final double MAX_TRANSLATION_SPEED_MPS = 5.21;
    public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = Math.PI * 4.0;

    // Driver speed modes (multiply by max speed)
    public static final double NORMAL_SPEED_SCALE         = 0.65; // 5.21 * 0.50 = ~2.6 m/s
    public static final double NORMAL_ROTATION_SCALE      = 0.30; // 4pi  * 0.30 = ~3.8 rad/s
    public static final double PRECISION_SPEED_SCALE      = 0.20; // 5.21 * 0.20 = ~1.0 m/s
    public static final double PRECISION_ROTATION_SCALE   = 0.10;
    public static final double FAST_SPEED_SCALE           = 1.0;
    public static final double JOYSTICK_DEADBAND     = 0.05; // slightly larger to reduce touchiness
    // Max rate the commanded x/y can change, in stick units (1.0 = full stick) per second.
    // Smooths stick noise/hard reversals into a ramp instead of an instant jump.
    // Starting value - tune on-robot for feel.
    public static final double TRANSLATION_SLEW_RATE_PER_SEC = 3.0; // 0 -> full stick in ~1/3 sec
    // Separate (higher) rate for rotation - drivers expect snappier turning than translation,
    // so this is intentionally looser than the translation limit. Starting value - tune on-robot.
    public static final double ROTATION_SLEW_RATE_PER_SEC = 6.0; // 0 -> full stick in ~1/6 sec

    // Module positions on robot frame (meters from center)
    public static final Translation2d FRONT_LEFT_LOCATION = new Translation2d(WHEEL_BASE_METERS / 2.0, TRACK_WIDTH_METERS / 2.0);
    public static final Translation2d FRONT_RIGHT_LOCATION = new Translation2d(WHEEL_BASE_METERS / 2.0, -TRACK_WIDTH_METERS / 2.0);
    public static final Translation2d BACK_LEFT_LOCATION = new Translation2d(-WHEEL_BASE_METERS / 2.0, TRACK_WIDTH_METERS / 2.0);
    public static final Translation2d BACK_RIGHT_LOCATION = new Translation2d(-WHEEL_BASE_METERS / 2.0, -TRACK_WIDTH_METERS / 2.0);

    public static final String CAN_BUS_NAME = "Canivore";
    public static final int PIGEON_CAN_ID = 14;

    // Swerve module CAN IDs and CANcoder offsets (updated post-mechanical work)
    public static final int FRONT_LEFT_DRIVE_ID = 2;
    public static final int FRONT_LEFT_STEER_ID = 1;
    public static final int FRONT_LEFT_CANCODER_ID = 9;
    public static final double FRONT_LEFT_OFFSET_ROTATIONS = 0.488037109375;

    public static final int FRONT_RIGHT_DRIVE_ID = 4;
    public static final int FRONT_RIGHT_STEER_ID = 3;
    public static final int FRONT_RIGHT_CANCODER_ID = 10;
    public static final double FRONT_RIGHT_OFFSET_ROTATIONS = 0.209716796875;

    public static final int BACK_LEFT_DRIVE_ID = 8;
    public static final int BACK_LEFT_STEER_ID = 7;
    public static final int BACK_LEFT_CANCODER_ID = 12;
    public static final double BACK_LEFT_OFFSET_ROTATIONS = -0.3017578125;

    public static final int BACK_RIGHT_DRIVE_ID = 6;
    public static final int BACK_RIGHT_STEER_ID = 5;
    public static final int BACK_RIGHT_CANCODER_ID = 11;
    public static final double BACK_RIGHT_OFFSET_ROTATIONS = 0.395263671875;

    // Motor inversions (set by Tuner X based on motor mounting)
    public static final boolean FRONT_LEFT_DRIVE_INVERTED = false;
    public static final boolean FRONT_LEFT_STEER_INVERTED = true;
    public static final boolean FRONT_RIGHT_DRIVE_INVERTED = true;
    public static final boolean FRONT_RIGHT_STEER_INVERTED = true;
    public static final boolean BACK_LEFT_DRIVE_INVERTED = false;
    public static final boolean BACK_LEFT_STEER_INVERTED = true;
    public static final boolean BACK_RIGHT_DRIVE_INVERTED = true;
    public static final boolean BACK_RIGHT_STEER_INVERTED = true;

    // Gear ratios (drive train specifications)
    public static final double DRIVE_GEAR_RATIO = 6.122448979591837;
    public static final double STEER_GEAR_RATIO = 21.428571428571427;
    public static final double COUPLING_RATIO = 3.5714285714285716;
    public static final Current SLIP_CURRENT = Amps.of(120.0);

    // PID gains (tuned via SysId characterization tool)
    public static final class SteerGains {
      public static final double kP = 25.601;
      public static final double kI = 0.0;
      public static final double kD = 0.62218;
      public static final double kS = 0.12222;
      public static final double kV = 0;
      public static final double kA = 0;
    }

    public static final class DriveGains {
      public static final double kP = 0.13816;
      public static final double kI = 0.0;
      public static final double kD = 0.0;
      public static final double kS = 0.17978;//0.17399;
      public static final double kV = 0.11294;//0.11894;
      public static final double kA = 0.0017;//0.003069;
    }

    public static final ClosedLoopOutputType STEER_CLOSED_LOOP_OUTPUT = ClosedLoopOutputType.Voltage;
    public static final ClosedLoopOutputType DRIVE_CLOSED_LOOP_OUTPUT = ClosedLoopOutputType.Voltage;
    public static final SteerFeedbackType STEER_FEEDBACK_TYPE = SteerFeedbackType.FusedCANcoder;

    // Motor configuration helpers (used by TunerConstants)
    public static TalonFXConfiguration createDriveMotorConfig() {
      TalonFXConfiguration config = new TalonFXConfiguration();
      config.Slot0.kP = DriveGains.kP;
      config.Slot0.kI = DriveGains.kI;
      config.Slot0.kD = DriveGains.kD;
      config.Slot0.kS = DriveGains.kS;
      config.Slot0.kV = DriveGains.kV;
      config.Slot0.kA = DriveGains.kA;
      config.ClosedLoopGeneral.ContinuousWrap = false;
      // Stator limit caps torque/heat inside the motor.
      // Supply limit caps battery draw — 4 motors x 35A = 140A max drive draw (reduced from 160A to help brownouts).
      config.CurrentLimits.StatorCurrentLimit = 60.0;
      config.CurrentLimits.StatorCurrentLimitEnable = true;
      config.CurrentLimits.SupplyCurrentLimit = 35.0; // reduced from 40 — 140A combined vs 160A
      config.CurrentLimits.SupplyCurrentLimitEnable = true;
      // Open-loop ramp: 100ms to full speed — staggers current rise across all 4 motors on hard acceleration.
      // Barely perceptible to driver but significantly reduces simultaneous current spike.
      config.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = 0.1;
      return config;
    }

    public static TalonFXConfiguration createSteerMotorConfig() {
      TalonFXConfiguration config = new TalonFXConfiguration();
      config.Slot0.kP = SteerGains.kP;
      config.Slot0.kI = SteerGains.kI;
      config.Slot0.kD = SteerGains.kD;
      config.Slot0.kS = SteerGains.kS;
      config.Slot0.kV = SteerGains.kV;
      config.Slot0.kA = SteerGains.kA;
      config.Slot0.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;
      config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.02;
      config.ClosedLoopGeneral.ContinuousWrap = true;
      config.CurrentLimits.StatorCurrentLimit = 60.0;
      config.CurrentLimits.StatorCurrentLimitEnable = true;
      return config;
    }

    public static CANcoderConfiguration createCancoderConfig() {
      CANcoderConfiguration config = new CANcoderConfiguration();
      config.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
      return config;
    }
  }

  // Vision cameras for AprilTag pose estimation and object detection
  public static final class Vision {
    // Camera names (NetworkTables identifiers)
    public static final String LL_FRONT_NAME = "limelight-front";
    public static final String PV_BACK_LEFT_NAME = "RLTagPV";
    public static final String PV_BACK_RIGHT_NAME = "RRTagPV";
    public static final String OBJ_CAMERA_NAME = "FObjPV";

    // Pose estimation filters
    public static final double MAX_AMBIGUITY = 0.3;
    public static final double MAX_POSE_DIFFERENCE_METERS = 0.75;
    public static final int MIN_TAG_COUNT_FOR_MULTI = 2;

    // Trust levels (lower = more trust) - Limelight > PhotonVision > QuestNav > Odometry
    public static final double[] LIMELIGHT_MULTI_TAG_STD_DEVS = {0.03, 0.03, 0.05};
    public static final double[] LIMELIGHT_SINGLE_TAG_STD_DEVS = {0.1, 0.1, 0.15};
    public static final double[] PHOTON_MULTI_TAG_STD_DEVS = {0.05, 0.05, 0.1};
    public static final double[] PHOTON_SINGLE_TAG_STD_DEVS = {0.15, 0.15, 0.25};
    public static final double[] ODOMETRY_STD_DEVS = {1.0, 1.0, 1.0};

    // Limelight 3 mounting (front center, tilted up 10 degrees)
    public static final double FRONT_LL_X_METERS = 0.3;
    public static final double FRONT_LL_Y_METERS = 0.0;
    public static final double FRONT_LL_Z_METERS = 0.2;
    public static final double FRONT_LL_ROLL_DEG = 0.0;
    public static final double FRONT_LL_PITCH_DEG = 10;
    public static final double FRONT_LL_YAW_DEG = 0.0;

    // PhotonVision Back Left (mounted on back, angled forward-left 135 degrees, tilted back 15 degrees)
    public static final double BACK_LEFT_PV_X_METERS = Units.inchesToMeters(-11.5);
    public static final double BACK_LEFT_PV_Y_METERS = Units.inchesToMeters(10.0);
    public static final double BACK_LEFT_PV_Z_METERS = Units.inchesToMeters(8.0);
    public static final double BACK_LEFT_PV_ROLL_DEG = 0.0;
    public static final double BACK_LEFT_PV_PITCH_DEG = 15.0;
    public static final double BACK_LEFT_PV_YAW_DEG = 135.0;
    public static final double BACK_LEFT_PV_FOV_DEG = 100.0;

    // PhotonVision Back Right (mounted on back, angled forward-right 225 degrees, tilted back 15 degrees)
    public static final double BACK_RIGHT_PV_X_METERS = Units.inchesToMeters(-11.5);
    public static final double BACK_RIGHT_PV_Y_METERS = Units.inchesToMeters(-10.0);
    public static final double BACK_RIGHT_PV_Z_METERS = Units.inchesToMeters(8.0);
    public static final double BACK_RIGHT_PV_ROLL_DEG = 0.0;
    public static final double BACK_RIGHT_PV_PITCH_DEG = 15.0;
    public static final double BACK_RIGHT_PV_YAW_DEG = 225.0;
    public static final double BACK_RIGHT_PV_FOV_DEG = 100.0;

    // PhotonVision Object Detection (front right corner, driver view camera)
    public static final double OBJ_CAMERA_X_METERS = Units.inchesToMeters(12.0);
    public static final double OBJ_CAMERA_Y_METERS = Units.inchesToMeters(5.5);
    public static final double OBJ_CAMERA_Z_METERS = Units.inchesToMeters(9.75);
    public static final double OBJ_CAMERA_ROLL_DEG = 0.0;
    public static final double OBJ_CAMERA_PITCH_DEG = 0.0;
    public static final double OBJ_CAMERA_YAW_DEG = 0.0;
    public static final double OBJ_CAMERA_FOV_DEG = 120.0;
    
    // Game piece height for object detection distance calculation (update when 2026 game piece is known)
    public static final double GAME_PIECE_HEIGHT_METERS = Units.inchesToMeters(6.0);
    
    public static final double MIN_TARGET_AREA_PERCENT = 0.1;
    public static final double MAX_TARGET_DISTANCE_METERS = 5.0;
  }

  // QuestNav SLAM sensor (USB/Ethernet connected IMU with visual odometry)
  public static final class QuestNav {
    // Measured 2026-03-02: 10.79in back, 11.88in left, 20.28in up. Facing backward (yaw 180).
    public static final double QUEST_X_METERS = Units.inchesToMeters(-10.79);
    public static final double QUEST_Y_METERS = Units.inchesToMeters(10.88);
    public static final double QUEST_Z_METERS = Units.inchesToMeters(20.28);
    public static final double QUEST_YAW_DEG = 180.0;

    // Failover timing (switch to Pigeon if QuestNav disconnects)
    public static final double MAX_QUESTNAV_DISCONNECT_TIME_SECONDS = 0.5;
    public static final double MAX_ANGULAR_RATE_DEG_PER_SEC = 720.0;
    
    // Trust levels (lower = more trust) - Like AprilTag vision, NOT odometry
    public static final double[] QUESTNAV_STD_DEVS = {0.08, 0.08, 0.07}; // Moving
    public static final double QUESTNAV_LATENCY_MS = 5.0;
    
    // 1) VELOCITY GATING (enforce "stopped robot" requirement)
    // Reject fusion during motion to prevent fighting PathPlanner
    public static final double MAX_LINEAR_SPEED_FOR_FUSION_MPS = 1.8; // ~5 in/s
    // Raised from 1.5 -> 3.0 rad/s (~86->172 deg/s) to allow fusion during moderate turns.
    // Revert to 1.5 if Quest causes estimator fighting during PathPlanner rotation.
    public static final double MAX_ANGULAR_SPEED_FOR_FUSION_RAD_PER_SEC = 3.0; // ~172 deg/s
    
    // Stopped trust (HIGHEST trust when robot not moving - like stationary AprilTag)
    public static final double[] QUESTNAV_STD_DEVS_STOPPED = {0.02, 0.02, 0.03}; // 2cm XY, 1.7° theta
    public static final double[] QUESTNAV_STD_DEVS_INITIAL = {0.01, 0.01, 0.02}; // 1cm XY, 1.1° theta
    
    // REACQUIRE gates (when stopped, widen gates to allow convergence)
    public static final double REACQUIRE_POS_GATE_METERS = 0.65; // 65cm when stopped
    public static final double REACQUIRE_ROT_GATE_DEGREES = 25.0; // 25° when stopped
    public static final double REACQUIRE_STOPPED_LINEAR_THRESHOLD = 0.05; // m/s
    public static final double REACQUIRE_STOPPED_ANGULAR_THRESHOLD = 0.05; // rad/s

    // === HEALTH MONITORING THRESHOLDS ===
    
    // Physical limits (for teleport detection)
    public static final double MAX_PHYSICAL_SPEED_MPS = 5.5; // Max robot speed + margin
    public static final double MAX_PHYSICAL_OMEGA_RAD_PER_SEC = 13.0; // ~745 deg/s
    public static final double PHYSICAL_PLAUSIBILITY_MARGIN = 1.3; // 30% over max for burst detection
    
    // Teleport rejection (absolute backstops)
    public static final double TELEPORT_TRANSLATION_METERS = 0.6; // 60cm jump in one frame
    // Raised from 0.9 -> 1.4 rad (~52->80 deg) to stop falsely flagging Quest during fast spins.
    // Revert to 0.9 if teleport detection misses real tracking glitches.
    public static final double TELEPORT_ROTATION_RADIANS = 1.4; // ~80° jump in one frame

  // Teleport gate option: only enforce when robot is moving fast
  public static final boolean TELEPORT_GATE_ONLY_WHEN_MOVING = true;

  // Teleport gate option: skip when robot is tilted on the ramp
  public static final double TELEPORT_GATE_MAX_TILT_DEGREES = 8.0;
    
    // Divergence detection (Quest vs Odom comparison)
    public static final double DIVERGENCE_THRESHOLD_METERS = 0.20; // 20cm disagreement per cycle
    // Raised from 15 -> 25 cycles to avoid false DEGRADED transitions during fast turns.
    // Revert to 15 if divergence detection feels too slow to catch real Quest drift.
    public static final int DIVERGENCE_PATIENCE_CYCLES = 25; // 25 bad cycles = 500ms @ 50Hz
    public static final int DIVERGENCE_RECOVERY_CYCLES = 25; // 25 good cycles to recover
    public static final double DIVERGENCE_ANGULAR_WEIGHT = 0.3; // Convert rad to meters (30cm per radian)
    
    // Startup validation
    public static final double VALIDATION_TOLERANCE_METERS = 0.15; // 15cm from seed pose
    public static final double VALIDATION_TIMEOUT_SEC = 0.5; // 500ms max wait
    public static final int VALIDATION_REQUIRED_STREAK = 5; // 5 consecutive good samples
    
    // Reset grace period
    public static final double POST_RESET_GRACE_SEC = 0.1; // 100ms after resetPose()
    
    // DT safety
    public static final double MIN_DT_FOR_IMPLIED_VELOCITY = 0.005; // 5ms minimum (avoid divide-by-zero)
    
    // Motion-aware trust scaling (replaces binary velocity gate for trust)
    // Reduced from 1.5 -> 1.2 to reduce theta penalty during moderate rotation.
    // Revert to 1.5 if Quest measurements feel too "sticky" when moving.
    public static final double MOVING_TRUST_DEGRADATION_FACTOR = 1.2; // 1.2x std dev when moving fast
    public static final double DEGRADED_TRUST_FACTOR = 5.0; // 5x std dev when DEGRADED
    public static final double UNHEALTHY_TRUST_FACTOR = 50.0; // 50x std dev when UNHEALTHY (almost no influence)

    // Recovery from UNHEALTHY: if Quest is self-stable while stopped, snap estimator back to Quest.
    // Samples UNHEALTHY_RECOVERY_SAMPLES frames; if max variance < threshold, force-accept Quest pose.
    public static final int UNHEALTHY_RECOVERY_SAMPLES = 10;   // ~200ms of samples at 50Hz
    public static final double UNHEALTHY_RECOVERY_VARIANCE_METERS = 0.05; // Quest must be stable within 5cm

    // === INITIALIZATION MODE ===
    public enum InitMode {
      COMP_SEED,    // Seed Quest to known auto start (match/competition)
      SHOP_RESUME   // Use Quest's existing tracking (practice/testing)
    }
    
    // Validation mode thresholds
    public static final double COMP_VALIDATION_TOLERANCE_METERS = 0.15; // Must match seed within 15cm
    public static final double SHOP_STABILITY_TOLERANCE_METERS = 0.05; // Must show <5cm drift while stopped
    public static final int SHOP_STABILITY_REQUIRED_CYCLES = 5; // 5 cycles of stability (100ms)
  }

  // Autonomous path following (PathPlanner PID tuning)
  public static final class Auto {
    // Translation PID — raised from 1.5 to fight ball resistance and contact at competition
    public static final double TRANSLATION_KP = 2.5;  
    public static final double TRANSLATION_KI = 0.0;
    public static final double TRANSLATION_KD = 0.0;
    
    // Rotation PID (trust your SysId steer gains!)
    public static final double ROTATION_KP = 3.5;     
    public static final double ROTATION_KI = 0.0;
    public static final double ROTATION_KD = 0.0;
    
    public static final double MAX_MODULE_SPEED_MPS = 3.5; // PathPlanner cap — independent of teleop max
    
    // Starting pose validation (how close robot must be to expected start)
    public static final double STARTING_POSE_TOLERANCE_METERS = 0.15;
    public static final double STARTING_POSE_TOLERANCE_DEGREES = 5.0;
    public static final double VISION_INITIALIZATION_TIMEOUT_SECONDS = 7.0;
    public static final Pose2d DEFAULT_FALLBACK_POSE = StartingPositions.BLUE_REBUILT_RIGHT_CORNER;
    
    // Post-path correction timeout (SmartDrive precision phase)
    public static final double POST_PATH_CORRECTION_TIMEOUT_S = 3.0;

    // ShootInPlace auto timing — tune these to match flywheel spin-up and ball count
    public static final double SHOOT_IN_PLACE_SPINUP_SECONDS = 2.0; // time to reach target RPS
    public static final double SHOOT_IN_PLACE_SHOOT_SECONDS  = 8.0; // feed window for ~8 balls
  }

  // BLine-Lib autonomous-routine tuning, see BLineAutoRoutines.
  // A separate controller from PathPlanner's - these gains are NOT reused from Auto above
  // and are untuned starting points, not measured values. Tune on the robot before relying on them.
  public static final class BLineAuto {
    public static final double TRANSLATION_KP = 2.5;
    public static final double TRANSLATION_KI = 0.0;
    public static final double TRANSLATION_KD = 0.0;

    public static final double ROTATION_KP = 3.5;
    public static final double ROTATION_KI = 0.0;
    public static final double ROTATION_KD = 0.0;

    public static final double CROSS_TRACK_KP = 1.0;
    public static final double CROSS_TRACK_KI = 0.0;
    public static final double CROSS_TRACK_KD = 0.0;

    // Process-wide fallback constraints BLine uses when a path doesn't set its own.
    public static final double DEFAULT_MAX_VELOCITY_MPS = 3.5;
    public static final double DEFAULT_MAX_ACCELERATION_MPS2 = 3.5;
    public static final double DEFAULT_MAX_VELOCITY_DEG_PER_SEC = 540.0;
    public static final double DEFAULT_MAX_ACCELERATION_DEG_PER_SEC2 = 720.0;
    public static final double DEFAULT_END_TRANSLATION_TOLERANCE_METERS = 0.05;
    public static final double DEFAULT_END_ROTATION_TOLERANCE_DEG = 2.0;
    public static final double DEFAULT_INTERMEDIATE_HANDOFF_RADIUS_METERS = 0.45;
  }

  // Field positions (all blue alliance - red is mirrored automatically)
  public static final class StartingPositions {
    
    
    // TUNING POSITION
    public static final Pose2d PID_TUNING_POSITION = new Pose2d(1.270, 2.230, Rotation2d.fromDegrees(0.0));
    // LED CALIBRATION TEST POSITION (from actual Limelight reading)
    public static final Pose2d LED_TEST_POSITION = new Pose2d(1.2748, 2.3987, Rotation2d.fromDegrees(-6.56));
    
    // Staging poses (Phase 1: PathPlanner pathfind targets)
    public static final Pose2d BLUE_REBUILT_HUB_RIGHT_ACCURATE = new Pose2d(3.560, 3.850, Rotation2d.fromDegrees(90.0)); 
    public static final Pose2d BLUE_REBUILT_RIGHT_CORNER = new Pose2d(0.4826, 0.4191, Rotation2d.fromDegrees(0.0)); 
    public static final Pose2d RED_REBUILT_RIGHT_CORNER = new Pose2d(16.4592, 7.5819, Rotation2d.fromDegrees(0.0)); 
    // Practice-field seed pose for Red - physically place robot at left wall (mirrored from Blue right corner Y)
    public static final Pose2d RED_PRACTICE_SEED = new Pose2d(9.27, 7.6239, Rotation2d.fromDegrees(180.0));
    public static final Pose2d BLUE_ALLIANCE_LEFTBUMP = new Pose2d(3.512, 5.489, Rotation2d.fromDegrees(0.0)); 
    public static final Pose2d PRECISE_BLUE_ALLIANCE_LEFTBUMP = new Pose2d(3.712, 5.489, Rotation2d.fromDegrees(0.0)); 
    public static final Pose2d BLUE_ALLIANCE_RIGHTBUMP = new Pose2d(3.512, 2.393, Rotation2d.fromDegrees(0.0)); 
    public static final Pose2d PRECISE_BLUE_ALLIANCE_RIGHTBUMP = new Pose2d(3.712, 2.393, Rotation2d.fromDegrees(0.0)); 
    public static final Pose2d BLUE_ALLIANCE_RIGHTOWER = new Pose2d(1.755, 3.29, Rotation2d.fromDegrees(.0)); 
    public static final Pose2d PRECISE_BLUE_ALLIANCE_RIGHTOWER = new Pose2d(1.555, 3.29, Rotation2d.fromDegrees(.0)); 

    // Straight-on shot seed poses — robot faces hub at 0deg, Y=4.022 (hub center Y).
    // X = hub_center_x(4.612) - robot_center_to_hub_distance. Use START button to seed these.
    // HUBCLOSE original measured pose (not straight-on, kept for reference):
    public static final Pose2d SHOT_SEED_HUBCLOSE   = new Pose2d(3.475, 4.005, Rotation2d.fromDegrees(0.0));
    public static final Pose2d SHOT_SEED_HUB1_7M    = new Pose2d(2.94,  4.01,  Rotation2d.fromDegrees(0.0)); // ~1.67m from hub
    public static final Pose2d SHOT_SEED_HUB_RIGHT_ACCURATE = new Pose2d(3.560, 3.850, Rotation2d.fromDegrees(90.0)); // BLUE_REBUILT_HUB_RIGHT_ACCURATE — up against hub facing left
    public static final Pose2d SHOT_SEED_RIGHT_BUMP = new Pose2d(3.620, 2.449, Rotation2d.fromDegrees(0.0)); // ShootInPlaceRight start
    public static final Pose2d SHOT_SEED_RIGHT_BUMP_STAGING = new Pose2d(3.000, 2.515, Rotation2d.fromDegrees(0.0)); // 0.62m back from SHOT_SEED_RIGHT_BUMP
    public static final Pose2d SHOT_SEED_LEFT_BUMP  = new Pose2d(3.785, 5.478, Rotation2d.fromDegrees(0.0)); // ShootInPlaceLeft start
    public static final Pose2d SHOT_SEED_LEFT_BUMP_STAGING  = new Pose2d(3.000, Field.FIELD_WIDTH_METERS - 2.515, Rotation2d.fromDegrees(0.0)); // 0.62m back from SHOT_SEED_LEFT_BUMP
    public static final Pose2d SHOT_SEED_OUTPOST        = new Pose2d(0.4826, 0.4191, Rotation2d.fromDegrees(0.0)); // BLUE_REBUILT_RIGHT_CORNER / outpost start
    public static final Pose2d SHOT_SEED_BACK_WALL_RIGHT = new Pose2d(0.483, 2.500, Rotation2d.fromDegrees(0.0)); // RIGHT_CORNER measured 2026-03-17
    public static final Pose2d SHOT_SEED_RIGHT_CORNER = new Pose2d(0.483,  2.500,  Rotation2d.fromDegrees(0.0)); // RIGHT_CORNER measured 2026-03-17
    public static final Pose2d SHOT_SEED_2M   = new Pose2d(2.612, 4.022, Rotation2d.fromDegrees(0.0)); // 4.612-2.0
    public static final Pose2d SHOT_SEED_2_5M = new Pose2d(2.112, 4.022, Rotation2d.fromDegrees(0.0)); // 4.612-2.5
    public static final Pose2d SHOT_SEED_3M   = new Pose2d(1.612, 4.022, Rotation2d.fromDegrees(0.0)); // 4.612-3.0
    public static final Pose2d SHOT_SEED_4M   = new Pose2d(0.612, 4.022, Rotation2d.fromDegrees(0.0)); // 4.612-4.0
    public static final Pose2d SHOT_SEED_4_5M = new Pose2d(0.112, 4.022, Rotation2d.fromDegrees(0.0)); // 4.612-4.5

    // Test target for the Y button, facing the blue alliance wall. Matches the waypoint in
    // deploy/autos/paths/ethan-test-path.json. The staging pose is 0.6m in front of it.
    public static final Pose2d JONAH_TEST_STAGING = new Pose2d(2.72, 7.00, Rotation2d.fromDegrees(270.0));
    public static final Pose2d JONAH_TEST         = new Pose2d(2.72,   7.495, Rotation2d.fromDegrees(270.0));
    public static final Pose2d ETHAN_TEST_STAGING = new Pose2d(1.900, 5.95, Rotation2d.fromDegrees(180.0));
    public static final Pose2d ETHAN_TEST         = new Pose2d(1.126,   5.779, Rotation2d.fromDegrees(180.0));

    // AUTO RESET POSE STAGING
    public static final Pose2d BLUE_AUTO_START_POS_FAR_RIGHT = new Pose2d(5.533, 1.185, Rotation2d.fromDegrees(180.0));
    
    // Precision poses (Phase 2: AutoPilot final targets)
    
    // AUTO RESET POSE PRECISE
    public static final Pose2d PRECISE_BLUE_AUTO_START_POS_FAR_RIGHT = new Pose2d(6.033, 0.985, Rotation2d.fromDegrees(180.0));

    // ShootInPlace auto starting poses — Blue side. PoseInitializer flips these for Red automatically.
    public static final Pose2d SHOOT_IN_PLACE_START_RIGHT          = new Pose2d(3.620, 2.515, Rotation2d.fromDegrees(0.0));
    public static final Pose2d SHOOT_IN_PLACE_START_RIGHT_ACCURATE = new Pose2d(3.560, 3.850, Rotation2d.fromDegrees(90.0)); // up against hub facing left
    public static final Pose2d SHOOT_IN_PLACE_START_LEFT           = new Pose2d(3.620, Field.FIELD_WIDTH_METERS - 2.515, Rotation2d.fromDegrees(0.0));
    public static final Pose2d SHOOT_IN_PLACE_START_CENTER         = new Pose2d(3.620, Field.FIELD_WIDTH_METERS / 2.0, Rotation2d.fromDegrees(0.0));
  }

  // Field constants used for fixed target mirroring (2026 field - we still practice on it)
  //
  // Field X zones (blue-origin, all in meters):
  //
  //   0.000 ──────────────────────────────── 4.030  ALLIANCE ZONE (blue)
  //                                                   Hub center at X=4.612 (181.56in from wall).
  //
  //   4.030 ──────────────────────────────── 5.208  HUB / BUMP / TRENCH STRIP
  //                                                   Hub structure (47in square) + bump + net occupy this strip.
  //
  //   5.208 ──────────────────────────────── 11.305  NEUTRAL ZONE
  //                                                   120in each side of center line (240in total), full width.
  //
  //   11.305 ─────────────────────────────── 12.481  OPPONENT HUB / BUMP / TRENCH STRIP
  //                                                   Mirror of blue strip.
  //
  //   12.481 ─────────────────────────────── 16.511  OPPONENT ALLIANCE ZONE (red)
  //
  public static final class Field {
    public static final double FIELD_LENGTH_METERS = Units.inchesToMeters(650.12); // 2026 AndyMark perimeter
    public static final double FIELD_WIDTH_METERS  = Units.inchesToMeters(316.64);
    // Alliance zone: 158.60in from each alliance wall.
    public static final double ALLIANCE_ZONE_LENGTH_METERS = Units.inchesToMeters(158.60);
    // Neutral zone: 120in each side of the center line (240in total), full field width.
    // The gap between ALLIANCE_ZONE_LENGTH and NEUTRAL_ZONE_LOW_X is the hub/bump/trench dead zone.
    public static final double NEUTRAL_ZONE_HALF_LENGTH_METERS = Units.inchesToMeters(120.0);
    public static final double NEUTRAL_ZONE_LOW_X_METERS  = (FIELD_LENGTH_METERS / 2.0) - NEUTRAL_ZONE_HALF_LENGTH_METERS;
    public static final double NEUTRAL_ZONE_HIGH_X_METERS = (FIELD_LENGTH_METERS / 2.0) + NEUTRAL_ZONE_HALF_LENGTH_METERS;
  }

  // Hub centers for aiming
  public static final class HubCenters {
    public static final Pose2d BLUE_HUB_CENTER = new Pose2d(4.612, 4.022, Rotation2d.fromDegrees(0.0));
    public static final Pose2d RED_HUB_CENTER = new Pose2d(
        Field.FIELD_LENGTH_METERS - BLUE_HUB_CENTER.getX(),
        Field.FIELD_WIDTH_METERS  - BLUE_HUB_CENTER.getY(),
        Rotation2d.fromDegrees(180.0));

    // Bump no-shoot zone: 73in x 47in rectangle centered on each hub.
    // Auto shoot is suppressed when the robot is inside this area — the tilted surface
    // makes accurate shots unreliable and the robot is too close for any shot profile.
    public static final double BUMP_HALF_WIDTH_X_METERS = Units.inchesToMeters(73.0 / 2.0);
    public static final double BUMP_HALF_WIDTH_Y_METERS = Units.inchesToMeters(47.0 / 2.0);
  }

  // Hub opening geometry
  public static final class HubOpening {
    public static final double OPENING_HEIGHT_METERS = Units.inchesToMeters(72.0);
    public static final double OPENING_WIDTH_METERS = Units.inchesToMeters(41.0);
    public static final double OPENING_HALF_WIDTH_METERS = OPENING_WIDTH_METERS / 2.0;

    public static final Pose3d BLUE_HUB_OPENING_CENTER = new Pose3d(
        HubCenters.BLUE_HUB_CENTER.getX(),
        HubCenters.BLUE_HUB_CENTER.getY(),
        OPENING_HEIGHT_METERS,
        new Rotation3d());

    public static final Pose3d RED_HUB_OPENING_CENTER = new Pose3d(
        HubCenters.RED_HUB_CENTER.getX(),
        HubCenters.RED_HUB_CENTER.getY(),
        OPENING_HEIGHT_METERS,
        new Rotation3d());
  }

  // AutoPilot precision navigation library (singleton instances)
  public static final class AutoPilotConstants {
    // Precision profile (SmartDrive Phase 2)
    private static final APConstraints PRECISION_CONSTRAINTS = new APConstraints()
        .withAcceleration(10.0)//8 to 12
        .withJerk(5.0);//4 to 6
    
    private static final APProfile PRECISION_PROFILE = new APProfile(PRECISION_CONSTRAINTS)
        .withErrorXY(Centimeters.of(6))//5 to 8
        .withErrorTheta(Degrees.of(1.5))//1 to 3
        .withBeelineRadius(Centimeters.of(10));//8 to 12

    public static final Autopilot PRECISION_AUTOPILOT = new Autopilot(PRECISION_PROFILE);

    /*
     * Heading PID for the precision approach. AutoPilot only plans X/Y motion and tells us
     * which way to face; this controller turns that heading error into a rotation speed.
     * Same gains as SnapToHeadingFixed, which is already proven on the robot. A plain
     * "error = speed" rule was too weak near the target: 3 degrees off asked for only
     * ~0.05 rad/s, not enough to turn the robot, so it stalled short of the final heading.
     */
    public static final double HEADING_KP = 5.0;
    public static final double HEADING_KD = 0.1;
  }
}


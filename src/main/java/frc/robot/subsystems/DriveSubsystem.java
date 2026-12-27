package frc.robot.subsystems;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import org.wpilib.command2.sysid.SysIdRoutine;
import frc.robot.RobotState;
import frc.robot.util.SmartLogger;
import org.littletonrobotics.junction.Logger;

// Swerve drivetrain - extends CTRE's CommandSwerveDrivetrain with GyroSubsystem integration.
// AutoPilot logic lives in commands, not here.
public class DriveSubsystem extends CommandSwerveDrivetrain {
  private final GyroSubsystem gyro;
  private final RobotState robotState;
  
  // Swerve requests for different drive modes
  private final SwerveRequest.FieldCentric fieldCentricDrive = new SwerveRequest.FieldCentric();

  /*
   * Robot-centric requests come from the autonomous controllers (PathPlanner, AutoPilot, BLine),
   * so they use closed-loop Velocity mode: each drive motor uses its SysId gains (DriveGains
   * kS/kV/kP) to hit the exact wheel speed asked for. The default, open-loop voltage, just
   * scales speed into a voltage - so the tiny speeds AutoPilot asks for near its target
   * (a few cm/s) came out as a fraction of a volt, less than the ~0.18V (kS) needed to
   * overcome friction, and the robot stalled short of the target.
   */
  private final SwerveRequest.RobotCentric robotCentricDrive = new SwerveRequest.RobotCentric()
      .withDriveRequestType(DriveRequestType.Velocity);

  private int logCounter = 0;

  public DriveSubsystem(RobotState robotState, GyroSubsystem gyro) {
    super(
        frc.robot.generated.TunerConstants.DrivetrainConstants,
        frc.robot.generated.TunerConstants.FrontLeft,
        frc.robot.generated.TunerConstants.FrontRight,
        frc.robot.generated.TunerConstants.BackLeft,
        frc.robot.generated.TunerConstants.BackRight
    );
    
    this.robotState = robotState;
    this.gyro = gyro;
  }

  @Override
  public void periodic() {
    super.periodic();
    
    ChassisVelocities speeds = getRobotRelativeSpeeds();
    
    // Log chassis speeds
    Logger.recordOutput("Drive/ChassisSpeed/VX", speeds.vx);
    Logger.recordOutput("Drive/ChassisSpeed/VY", speeds.vy);
    Logger.recordOutput("Drive/ChassisSpeed/Omega", speeds.omega);
    
    double translationSpeed = Math.hypot(speeds.vx, speeds.vy);
    Logger.recordOutput("Drive/ChassisSpeed/TranslationMagnitude", translationSpeed);
    
    Logger.recordOutput("Drive/GyroYawDeg", getGyroRotation().getDegrees());
    Logger.recordOutput("Drive/Pose", getState().Pose);
    
    Rotation2d operatorForward = getOperatorForwardDirection();
    Pose2d currentPose = robotState.getRobotPose();
    Pose2d fieldForwardPose = new Pose2d(currentPose.getTranslation(), operatorForward);
    
    Logger.recordOutput("Drive/FieldForwardDirection", fieldForwardPose);
    Logger.recordOutput("Drive/FieldForwardDegrees", operatorForward.getDegrees());

    // Log module states every 5th cycle (not every cycle)
    if (logCounter % 5 == 0) {
      SwerveModuleVelocity[] moduleStates = getState().ModuleVelocities;
      Logger.recordOutput("Drive/ModuleStates/FrontLeft/Angle", normalizeAngle(moduleStates[0].angle.getDegrees()));
      Logger.recordOutput("Drive/ModuleStates/FrontLeft/Speed", moduleStates[0].velocity);
      Logger.recordOutput("Drive/ModuleStates/FrontRight/Angle", normalizeAngle(moduleStates[1].angle.getDegrees()));
      Logger.recordOutput("Drive/ModuleStates/FrontRight/Speed", moduleStates[1].velocity);
      Logger.recordOutput("Drive/ModuleStates/BackLeft/Angle", normalizeAngle(moduleStates[2].angle.getDegrees()));
      Logger.recordOutput("Drive/ModuleStates/BackLeft/Speed", moduleStates[2].velocity);
      Logger.recordOutput("Drive/ModuleStates/BackRight/Angle", normalizeAngle(moduleStates[3].angle.getDegrees()));
      Logger.recordOutput("Drive/ModuleStates/BackRight/Speed", moduleStates[3].velocity);
    }
    
    // Log module positions
    var modulePositions = getModulePositions();
    Logger.recordOutput("Drive/ModulePositions/FrontLeft", modulePositions[0].distance);
    Logger.recordOutput("Drive/ModulePositions/FrontRight", modulePositions[1].distance);
    Logger.recordOutput("Drive/ModulePositions/BackLeft", modulePositions[2].distance);
    Logger.recordOutput("Drive/ModulePositions/BackRight", modulePositions[3].distance);

    logCounter++;
  }
  
  // Resets Pigeon yaw to 0.
  public void resetGyroToZero() {
    gyro.setHeading(0.0);
  }

  // Seeds the Pigeon to a specific heading so CTRE field-centric math uses the correct offset.
  public void setGyroHeading(Rotation2d heading) {
    gyro.setHeading(heading.getDegrees());
  }

  /*
   * Tells the robot it is facing straight downfield (away from our driver station) and
   * makes "forward" on the stick mean downfield. Used by the START button, and while
   * disabled whenever the Driver Station reports a new alliance.
   *
   * In 2027, WPILib and CTRE measure field angles with +X pointing toward the BLUE
   * alliance wall - the opposite of the 2026 code. So downfield is 180 deg for blue and
   * 0 deg for red. The gyro heading and the operator "forward" are set to the same angle,
   * which is what makes pushing the stick forward drive the robot downfield.
   */
  public void setHeadingToDownfield(Alliance alliance) {
    Rotation2d downfield = alliance == Alliance.RED ? Rotation2d.ZERO : Rotation2d.k180deg;
    setGyroHeading(downfield);
    setOperatorForwardDirectionCustom(downfield);
  }

  // CTRE's setOperatorForwardDirection(alliance) also ends up here, so every change is logged.
  @Override
  public void setOperatorForwardDirectionCustom(Rotation2d fieldDirection) {
    super.setOperatorForwardDirectionCustom(fieldDirection);
    // Mark perspective as applied so CommandSwerveDrivetrain.periodic() won't overwrite it.
    m_hasAppliedOperatorPerspective = true;

    Logger.recordOutput("Drive/OperatorPerspectiveLocked", true);
    Logger.recordOutput("Drive/OperatorPerspectiveForward", fieldDirection.getDegrees());

    SmartLogger.logConsole("Operator perspective locked to: " + fieldDirection.getDegrees() + " deg", "Drive");
  }

  public void drive(double xVelocity, double yVelocity, double rotationalVelocity, boolean fieldRelative) {
    if (fieldRelative) {
      setControl(fieldCentricDrive
          .withVelocityX(xVelocity)
          .withVelocityY(yVelocity)
          .withRotationalRate(rotationalVelocity));
    } else {
      setControl(robotCentricDrive
          .withVelocityX(xVelocity)
          .withVelocityY(yVelocity)
          .withRotationalRate(rotationalVelocity));
    }
  }

  public void driveRobotRelative(ChassisVelocities speeds) {
    setControl(robotCentricDrive
        .withVelocityX(speeds.vx)
        .withVelocityY(speeds.vy)
        .withRotationalRate(speeds.omega));
  }

  public ChassisVelocities getRobotRelativeSpeeds() {
    return super.getKinematics().toChassisVelocities(getState().ModuleVelocities);
  }

  public org.wpilib.math.kinematics.SwerveModulePosition[] getModulePositions() {
    return getState().ModulePositions;
  }

  public Rotation2d getGyroRotation() {
    return gyro.getRotation();
  }

  public double getGyroPitchDegrees() {
    return gyro.getPitchDegrees();
  }

  public double getGyroRollDegrees() {
    return gyro.getRollDegrees();
  }

  public void zeroHeading() {
    gyro.resetHeading();
  }

  public void lockWheels() {
    SwerveRequest.SwerveDriveBrake lockRequest = new SwerveRequest.SwerveDriveBrake();
    setControl(lockRequest);
    Logger.recordOutput("Drive/WheelsLocked", true);
  }
  
  private double normalizeAngle(double angleDegrees) {
    double normalized = angleDegrees % 360.0;
    if (normalized > 180.0) normalized -= 360.0;
    else if (normalized < -180.0) normalized += 360.0;
    return normalized;
  }

  // SysId characterization commands - wrap base class routines with explicit test selection
  // TODO(2027): Default SysId config/methodology gave poor results in 2026 (20+ runs, not
  // usable) - research better ramp rates/durations/setup before relying on this again.
  public Command sysIdQuasistaticTranslation(SysIdRoutine.Direction direction) {
    return runOnce(() -> selectTranslationRoutine())
      .andThen(sysIdQuasistatic(direction));
  }

  public Command sysIdDynamicTranslation(SysIdRoutine.Direction direction) {
    return runOnce(() -> selectTranslationRoutine())
      .andThen(sysIdDynamic(direction));
  }

  public Command sysIdQuasistaticSteer(SysIdRoutine.Direction direction) {
    return runOnce(() -> selectSteerRoutine())
      .andThen(sysIdQuasistatic(direction));
  }

  public Command sysIdDynamicSteer(SysIdRoutine.Direction direction) {
    return runOnce(() -> selectSteerRoutine())
      .andThen(sysIdDynamic(direction));
  }

  public Command sysIdQuasistaticRotation(SysIdRoutine.Direction direction) {
    return runOnce(() -> selectRotationRoutine())
      .andThen(sysIdQuasistatic(direction));
  }

  public Command sysIdDynamicRotation(SysIdRoutine.Direction direction) {
    return runOnce(() -> selectRotationRoutine())
      .andThen(sysIdDynamic(direction));
  }

  // m_sysIdRoutineTranslation/Steer/Rotation/ToApply are protected fields on the CTRE base
  // class - direct assignment, no reflection needed.
  private void selectTranslationRoutine() {
    m_sysIdRoutineToApply = m_sysIdRoutineTranslation;
  }

  private void selectSteerRoutine() {
    m_sysIdRoutineToApply = m_sysIdRoutineSteer;
  }

  private void selectRotationRoutine() {
    m_sysIdRoutineToApply = m_sysIdRoutineRotation;
  }
}

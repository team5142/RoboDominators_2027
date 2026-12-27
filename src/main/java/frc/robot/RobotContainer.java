package frc.robot;

import static frc.robot.Constants.DRIVER_CONTROLLER_PORT;

import org.wpilib.util.Alert;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.XboxController;
import org.wpilib.framework.RobotBase;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.JoystickButton;
import frc.robot.commands.drive.DriveWithJoysticks;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.GyroSubsystem;
import frc.robot.subsystems.PoseEstimatorSubsystem;
import frc.robot.subsystems.QuestNavSubsystem;
import frc.robot.util.FieldUtil;
import frc.robot.util.SmartLogger;

/*
 * Wires up robot hardware, controllers, and commands.
 *
 * 2027 bring-up: the swerve drivetrain, the Pigeon gyro, the driver controller, and
 * QuestNav fused into the pose estimator. Autos, PhotonVision, LEDs, the operator
 * controller and the drive-to-pose buttons are parked in src/holding (see the README
 * there) and come back one at a time.
 */
public class RobotContainer {
  // === CONFIGURATION ===
  public static final boolean COMPETITION_MODE = false; // Disable logs/streams for matches
  private static final boolean ENABLE_CONSOLE_LOGGING = !COMPETITION_MODE;

  // Driver Xbox controller on USB port defined in Constants
  private final XboxController driverController = new XboxController(DRIVER_CONTROLLER_PORT);

  private final Alert driverDisconnected = new Alert("Driver controller disconnected (port " + DRIVER_CONTROLLER_PORT + ").", Alert.Level.MEDIUM);

  // Subsystems - order here matches initialization order in constructor
  final RobotState robotState;
  final GyroSubsystem gyro;
  final DriveSubsystem driveSubsystem;
  final QuestNavSubsystem questNav;
  final PoseEstimatorSubsystem poseEstimator;

  private int periodicCounter = 0;

  // The alliance the heading was last set to face downfield for (null = not set yet)
  private Alliance headingSetForAlliance = null;

  // === CONSTRUCTOR - Runs once at robot boot ===
  public RobotContainer(RobotState robotState) {
    this.robotState = robotState;

    SmartLogger.configure(ENABLE_CONSOLE_LOGGING); // Configure first so all init logs work

    gyro = new GyroSubsystem();
    driveSubsystem = new DriveSubsystem(this.robotState, gyro);
    questNav = new QuestNavSubsystem();
    poseEstimator = new PoseEstimatorSubsystem(driveSubsystem, this.robotState, questNav);

    updateAllianceFromDriverStation();

    configureDefaultCommands();
    configureButtonBindings();

    SmartLogger.logConsole("RobotContainer initialized - drive + QuestNav bring-up", "Init Complete", 5);
  }

  // Set default commands (run when subsystems idle)
  private void configureDefaultCommands() {
    /*
     * In WPILib 2027, XboxController applies its own 0.1 deadband to every stick by
     * default. DriveWithJoysticks already applies our own deadband (JOYSTICK_DEADBAND),
     * and doing it twice would make the sticks feel different from last season, so the
     * controller's built-in deadband is turned off here.
     */
    driverController.setLeftXDeadband(0.0);
    driverController.setLeftYDeadband(0.0);
    driverController.setRightXDeadband(0.0);

    driveSubsystem.setDefaultCommand(
        new DriveWithJoysticks(
            driveSubsystem, robotState,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX(),
            () -> true,
      () -> false)); // Left bumper reserved for bump traversal.
  }

  // Map controller buttons to commands
  private void configureButtonBindings() {

    /*
     * START: fix the robot's heading without moving it. Use this when the robot was
     * turned on facing the wrong way. Point the robot straight downfield FIRST, then
     * press START. (WPILib 2027 calls this button MENU - the small button with three
     * lines, right of the Xbox logo. It is the same physical button as before.)
     *
     * DriveSubsystem.setHeadingToDownfield() sets both the Pigeon gyro heading and the
     * operator "forward" to downfield for our alliance - see the comment there.
     *
     * The pose estimator's heading is turned to match, so it doesn't see the Pigeon
     * jump. With QuestNav tracking, the heading already comes from the Quest at boot, so
     * START should only be needed when QuestNav is not working.
     *
     * In 2026, START ran SetStartingPoseCommand, which seeded the whole pose to a fixed
     * starting spot. That needs the 2027 starting positions, so it is still parked.
     */
    new JoystickButton(driverController, XboxController.Button.MENU.value)
        .onTrue(Commands.runOnce(() -> {
          driveSubsystem.setHeadingToDownfield(robotState.getAlliance());
          poseEstimator.resetHeading(FieldUtil.downfieldAngle(robotState.getAlliance()));
        }));
  }

  public void periodic() {
    periodicCounter++;
    updateAllianceFromDriverStation();
    setHeadingWhileDisabled();

    // Controller disconnect alert - shown in the Driver Station
    driverDisconnected.set(!driverController.isConnected());

    // Publish slow-changing fields at 10Hz - alliance/station don't change every loop
    if (periodicCounter % 5 == 0) {
      Logger.recordOutput("Robot/IsRedAlliance", robotState.getAlliance() == Alliance.RED);
      Logger.recordOutput("Robot/StationNumber", MatchState.getLocation().orElse(1));
    }
  }

  // Alliance comes straight from the Driver Station app's station selector (Blue/Red 1-3),
  // which is set manually during practice and by FMS during a real match - no FMS
  // connection is required for the DS app to report it. Defaults to Blue only if the DS
  // hasn't reported anything at all yet (e.g. very early in boot).
  private void updateAllianceFromDriverStation() {
    robotState.setAlliance(MatchState.getAlliance().orElse(Alliance.BLUE));
  }

  /*
   * While disabled, assume the robot was placed facing downfield and set its heading to
   * match - once when the Driver Station first reports an alliance, and again whenever
   * the alliance changes (e.g. switching the DS station from Blue 1 to Red 1).
   *
   * Without this, the Pigeon starts at 0 deg on boot. When 0 deg is not downfield for
   * our alliance (see FieldUtil.downfieldAngle), the robot would think it was facing the wrong way and
   * field-centric driving would be reversed until someone pressed START. (In 2026 the
   * auto-preview code did this job; it is parked with the autos.)
   *
   * Once the pose estimator has started from QuestNav, the Pigeon already holds the
   * Quest's real heading, which is better than assuming the robot faces downfield. Then
   * only the stick "forward" direction is updated for the new alliance.
   */
  private void setHeadingWhileDisabled() {
    if (!RobotBase.isDisabled()) {
      return;
    }
    MatchState.getAlliance().ifPresent(alliance -> {
      if (alliance != headingSetForAlliance) {
        if (poseEstimator.isInitialized()) {
          driveSubsystem.setOperatorForwardDirectionCustom(FieldUtil.downfieldAngle(alliance));
        } else {
          driveSubsystem.setHeadingToDownfield(alliance);
        }
        headingSetForAlliance = alliance;
      }
    });
  }
}

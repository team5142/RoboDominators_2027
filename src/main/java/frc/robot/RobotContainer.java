package frc.robot;

import static frc.robot.Constants.DRIVER_CONTROLLER_PORT;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.commands.drive.DriveWithJoysticks;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.GyroSubsystem;
import frc.robot.util.SmartLogger;

/*
 * Wires up robot hardware, controllers, and commands.
 *
 * DRIVE-ONLY for the 2027 bring-up: this is just the swerve drivetrain, the Pigeon gyro,
 * and the driver controller. Autos, vision, QuestNav, the pose estimator, LEDs, the
 * operator controller and the drive-to-pose buttons are parked in src/holding (see the
 * README there) and come back one at a time.
 */
public class RobotContainer {
  // === CONFIGURATION ===
  public static final boolean COMPETITION_MODE = false; // Disable logs/streams for matches
  private static final boolean ENABLE_CONSOLE_LOGGING = !COMPETITION_MODE;

  // Driver Xbox controller on USB port defined in Constants
  private final XboxController driverController = new XboxController(DRIVER_CONTROLLER_PORT);

  private final Alert driverDisconnected = new Alert("Driver controller disconnected (port " + DRIVER_CONTROLLER_PORT + ").", AlertType.kWarning);

  // Subsystems - order here matches initialization order in constructor
  final RobotState robotState;
  final GyroSubsystem gyro;
  final DriveSubsystem driveSubsystem;

  private int periodicCounter = 0;

  // === CONSTRUCTOR - Runs once at robot boot ===
  public RobotContainer(RobotState robotState) {
    this.robotState = robotState;

    SmartLogger.configure(ENABLE_CONSOLE_LOGGING); // Configure first so all init logs work

    gyro = new GyroSubsystem();
    driveSubsystem = new DriveSubsystem(this.robotState, gyro);

    updateAllianceFromDriverStation();

    configureDefaultCommands();
    configureButtonBindings();

    SmartLogger.logConsole("RobotContainer initialized - drive-only bring-up", "Init Complete", 5);
  }

  // Set default commands (run when subsystems idle)
  private void configureDefaultCommands() {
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
     * press START.
     *
     * Downfield is 0 deg on blue (toward the red wall) and 180 deg on red (toward the
     * blue wall). That heading goes to two places: the Pigeon gyro, so the drivetrain
     * knows which way it is facing, and the operator perspective, so pushing the stick
     * forward drives downfield.
     *
     * Before the bring-up, START ran SetStartingPoseCommand, which also re-seeded the
     * pose estimator and QuestNav. Those are parked, so for now only the two steps
     * above are left.
     */
    new JoystickButton(driverController, XboxController.Button.kStart.value)
        .onTrue(Commands.runOnce(() -> {
          boolean isRed = robotState.getAlliance() == Alliance.Red;
          Rotation2d downfield = Rotation2d.fromDegrees(isRed ? 180.0 : 0.0);
          driveSubsystem.setGyroHeading(downfield);
          driveSubsystem.setOperatorPerspectiveForward(downfield);
        }));
  }

  public void periodic() {
    periodicCounter++;
    updateAllianceFromDriverStation();

    // Controller disconnect alert - shown in the Driver Station
    driverDisconnected.set(!DriverStation.isJoystickConnected(driverController.getPort()));

    // Publish slow-changing fields at 10Hz - alliance/station don't change every loop
    if (periodicCounter % 5 == 0) {
      SmartDashboard.putBoolean("Robot/IsRedAlliance", robotState.getAlliance() == Alliance.Red);
      SmartDashboard.putNumber("Robot/StationNumber", DriverStation.getLocation().orElse(1));
    }
  }

  // Alliance comes straight from the Driver Station app's station selector (Blue/Red 1-3),
  // which is set manually during practice and by FMS during a real match - no FMS
  // connection is required for the DS app to report it. Defaults to Blue only if the DS
  // hasn't reported anything at all yet (e.g. very early in boot).
  private void updateAllianceFromDriverStation() {
    robotState.setAlliance(DriverStation.getAlliance().orElse(Alliance.Blue));
  }
}

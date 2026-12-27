package frc.robot;

import org.wpilib.system.RobotController;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import org.wpilib.command2.CommandScheduler;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import frc.robot.util.SmartLogger;

/*
 * Main robot class - runs on boot, manages all modes (auto/teleop/utility), 20ms loop.
 *
 * DRIVE-ONLY for the 2027 bring-up: no autonomous routine yet. Autonomous mode is allowed
 * but does nothing. The parked code (autos, vision, QuestNav, dashboard) is in src/holding.
 *
 * Logging uses AdvantageKit (LoggedRobot + Logger.recordOutput). On the real robot every
 * logged value is saved to a .wpilog file you can open in AdvantageScope, and is also
 * published live over NetworkTables. In simulation it is only published live.
 * The subsystems do not use AdvantageKit's IO layers yet, so logs can be viewed but
 * not replayed.
 *
 * WPILib 2027 renamed the mode methods: robotInit() is gone (that setup now goes in the
 * constructor), the "Init" methods are now "Start" (teleopInit -> teleopStart), and
 * test mode is now called utility mode.
 */
public class Robot extends LoggedRobot {

  private RobotContainer robotContainer;
  private RobotState robotState;

  private final Map<String, Integer> commandCounts = new HashMap<>();

  private boolean lowBatteryWarningShown = false;
  private boolean criticalBatteryWarningShown = false;
  private boolean matchActive = false;

  private double cachedBatteryVoltage = 0.0; // Cache to avoid multiple reads per loop
  private boolean lastBrownout = false;

  // Runs ONCE at robot boot - create subsystems
  public Robot() {
    com.ctre.phoenix6.SignalLogger.enableAutoLogging(false); // .hoot files off - turn on if CAN debugging needs them
    String projectName = "RoboDominators_2027";
    String teamNumber = "5142";
    String robotName = "Osprey";

    /*
     * Start AdvantageKit before anything else logs, so nothing is missed.
     * On the robot, logs are saved to the SystemCore's internal storage at
     * /home/systemcore/logs. (On the 2026 roboRIO this was /home/lvuser/logs.)
     * To download them, set AdvantageScope's "Robot Log Path" preference to this
     * same folder. CTRE's own .hoot logs (if turned on above) go there too.
     */
    Logger.recordMetadata("ProjectName", projectName);
    Logger.recordMetadata("TeamNumber", teamNumber);
    Logger.recordMetadata("RobotName", robotName);
    if (RobotBase.isReal()) {
      Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs"));
      Logger.setVendorLogDirectory("/home/systemcore/logs/");
    }
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();

    // Log every command start/finish/interrupt so logs show exactly what ran and when
    CommandScheduler.getInstance().onCommandInitialize(cmd -> {
      int count = commandCounts.getOrDefault(cmd.getName(), 0) + 1;
      commandCounts.put(cmd.getName(), count);
      Logger.recordOutput("Commands/" + cmd.getName(), true);
    });
    CommandScheduler.getInstance().onCommandFinish(cmd -> {
      int count = Math.max(0, commandCounts.getOrDefault(cmd.getName(), 0) - 1);
      commandCounts.put(cmd.getName(), count);
      Logger.recordOutput("Commands/" + cmd.getName(), count > 0);
    });
    CommandScheduler.getInstance().onCommandInterrupt(cmd -> {
      int count = Math.max(0, commandCounts.getOrDefault(cmd.getName(), 0) - 1);
      commandCounts.put(cmd.getName(), count);
      Logger.recordOutput("Commands/" + cmd.getName(), count > 0);
    });

    String initMsg = projectName + " " + teamNumber + " - " + robotName + "\n"
                    + "Drive-only bring-up\n"
                    + "Battery: " + RobotController.getBatteryVoltage() + "V";
    SmartLogger.logConsole(initMsg, "Robot Init", 15);

    try {
      robotState = new RobotState();
      robotContainer = new RobotContainer(robotState);
      SmartLogger.logConsole("Robot container initialized successfully");
    } catch (Exception e) {
      SmartLogger.logConsoleError("FATAL ERROR during robot initialization: " + e.getMessage());
      DriverStationErrors.reportError("Robot failed to initialize: " + e.getMessage(), true);
    }
  }

  // Runs EVERY 20ms in ALL modes - robot heartbeat
  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();

    // Read battery once per loop
    cachedBatteryVoltage = RobotController.getBatteryVoltage();

    // Check battery only when disabled (before match)
    if (!matchActive) {
      checkBatteryVoltage();
    }

    // Log battery voltage
    Logger.recordOutput("Battery/Voltage", cachedBatteryVoltage);

    // Check brownout
    boolean brownedOut = RobotController.isBrownedOut();
    Logger.recordOutput("Robot/BrownedOut", brownedOut);
    if (brownedOut && !lastBrownout) {
      SmartLogger.logConsoleError("BROWNOUT DETECTED");
    }
    lastBrownout = brownedOut;

    if (robotContainer != null) {
      robotContainer.periodic();
    }
  }

  // Check battery with proper hysteresis (disabled mode only)
  private void checkBatteryVoltage() {
    // Critical: < 10.0V
    if (cachedBatteryVoltage < 10.0 && !criticalBatteryWarningShown) {
      SmartLogger.logConsoleError("*** CRITICAL BATTERY: " + cachedBatteryVoltage + "V - CHARGE IMMEDIATELY!");
      DriverStationErrors.reportError("CRITICAL BATTERY: " + cachedBatteryVoltage + "V", false);
      criticalBatteryWarningShown = true;
    }
    // Reset critical when above 10.2V (0.2V hysteresis)
    if (cachedBatteryVoltage > 10.2) {
      criticalBatteryWarningShown = false;
    }

    // Low: < 11.4V
    if (cachedBatteryVoltage < 11.4 && !lowBatteryWarningShown) {
      SmartLogger.logConsoleError("!!! LOW BATTERY: " + cachedBatteryVoltage + "V - charge before next match");
      DriverStationErrors.reportWarning("Low battery: " + cachedBatteryVoltage + "V", false);
      lowBatteryWarningShown = true;
    }
    // Reset low when above 11.6V (0.2V hysteresis)
    if (cachedBatteryVoltage > 11.6) {
      lowBatteryWarningShown = false;
    }
  }

  @Override
  public void disabledStart() {
    matchActive = false;
    if (robotState != null) {
      robotState.setEnabled(false);
      robotState.setMode(RobotState.Mode.DISABLED);
    }

    Logger.recordOutput("Robot/Mode", "DISABLED");
    SmartLogger.logConsole("Robot DISABLED");
  }

  @Override
  public void autonomousStart() {
    if (robotState == null || robotContainer == null) {
      SmartLogger.logConsoleError("autonomousStart skipped - robot failed to initialize");
      return;
    }
    matchActive = true;
    robotState.setEnabled(true);
    robotState.setMode(RobotState.Mode.ENABLED_AUTO);

    Logger.recordOutput("Robot/Mode", "AUTO");
    SmartLogger.logConsole(">>> AUTONOMOUS MODE STARTED (no autos in drive-only bring-up) <<<", "Auto Start", 15);
  }

  @Override
  public void teleopStart() {
    if (robotState == null || robotContainer == null) {
      SmartLogger.logConsoleError("teleopStart skipped - robot failed to initialize");
      return;
    }
    matchActive = true;

    robotState.setEnabled(true);
    robotState.setMode(RobotState.Mode.ENABLED_TELEOP);

    Logger.recordOutput("Robot/Mode", "TELEOP");
    double gyroYaw = robotContainer.driveSubsystem.getGyroRotation().getDegrees();
    var teleopStartPose = robotContainer.driveSubsystem.getState().Pose;
    Logger.recordOutput("Transition/TeleopStartGyroYawDeg", gyroYaw);
    Logger.recordOutput("Transition/TeleopStartPose", teleopStartPose);
    SmartLogger.logConsole(">>> TELEOP started | gyro=" + String.format("%.1f", gyroYaw) + " deg | pose=" + SmartLogger.formatPose(teleopStartPose));
  }

  /*
   * Teleop driving is handled by the default command on the drive subsystem,
   * so there is nothing to do here. This empty method only exists to stop
   * WPILib printing "Default teleopPeriodic() method... Override me!" in the
   * Driver Station console. To get that reminder back, delete this method.
   */
  @Override
  public void teleopPeriodic() {}

  @Override
  public void utilityStart() {
    CommandScheduler.getInstance().cancelAll();
    if (robotState != null) {
      robotState.setMode(RobotState.Mode.TEST);
    }

    Logger.recordOutput("Robot/Mode", "TEST");
    SmartLogger.logConsole("UTILITY (test) mode started");
  }

  @Override
  public void simulationStart() {
    Logger.recordOutput("Robot/Mode", "SIMULATION");
    SmartLogger.logConsole("Simulation mode started");
  }

  // Returns false during the first 30 seconds of real-robot operation to suppress
  // hardware fault alerts that fire spuriously during boot and brownout recovery.
  public static boolean showHardwareAlerts() {
    return !RobotController.isBrownedOut() && Timer.getTimestamp() > 30.0;
  }
}

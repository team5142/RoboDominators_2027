package frc.robot;

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.HashMap;
import java.util.Map;
import org.littletonrobotics.junction.Logger;

import frc.robot.util.SmartLogger;

/*
 * Main robot class - runs on boot, manages all modes (auto/teleop/test), 20ms loop.
 *
 * DRIVE-ONLY for the 2027 bring-up: this is a plain TimedRobot with no AdvantageKit
 * logging setup and no autonomous routine. Autonomous mode is allowed but does nothing.
 * The parked code (autos, vision, QuestNav, dashboard) is in src/holding.
 */
public class Robot extends TimedRobot {

  private RobotContainer robotContainer;
  private RobotState robotState;

  private final Map<String, Integer> commandCounts = new HashMap<>();

  private boolean lowBatteryWarningShown = false;
  private boolean criticalBatteryWarningShown = false;
  private boolean matchActive = false;

  private double cachedBatteryVoltage = 0.0; // Cache to avoid multiple reads per loop
  private boolean lastBrownout = false;

  // Runs ONCE at robot boot - create subsystems
  @Override
  public void robotInit() {
    com.ctre.phoenix6.SignalLogger.enableAutoLogging(false); // .hoot files off - turn on if CAN debugging needs them
    String projectName = "RoboDominators_2027";
    String teamNumber = "5142";
    String robotName = "Osprey";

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
      DriverStation.reportError("Robot failed to initialize: " + e.getMessage(), true);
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

    // Log battery and current
    Logger.recordOutput("Battery/Voltage", cachedBatteryVoltage);
    Logger.recordOutput("Battery/Current", RobotController.getInputCurrent());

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
      DriverStation.reportError("CRITICAL BATTERY: " + cachedBatteryVoltage + "V", false);
      criticalBatteryWarningShown = true;
    }
    // Reset critical when above 10.2V (0.2V hysteresis)
    if (cachedBatteryVoltage > 10.2) {
      criticalBatteryWarningShown = false;
    }

    // Low: < 11.4V
    if (cachedBatteryVoltage < 11.4 && !lowBatteryWarningShown) {
      SmartLogger.logConsoleError("!!! LOW BATTERY: " + cachedBatteryVoltage + "V - charge before next match");
      DriverStation.reportWarning("Low battery: " + cachedBatteryVoltage + "V", false);
      lowBatteryWarningShown = true;
    }
    // Reset low when above 11.6V (0.2V hysteresis)
    if (cachedBatteryVoltage > 11.6) {
      lowBatteryWarningShown = false;
    }
  }

  @Override
  public void disabledInit() {
    matchActive = false;
    if (robotState != null) {
      robotState.setEnabled(false);
      robotState.setMode(RobotState.Mode.DISABLED);
    }

    Logger.recordOutput("Robot/Mode", "DISABLED");
    SmartLogger.logConsole("Robot DISABLED");
  }

  @Override
  public void autonomousInit() {
    if (robotState == null || robotContainer == null) {
      SmartLogger.logConsoleError("autonomousInit skipped - robot failed to initialize");
      return;
    }
    matchActive = true;
    robotState.setEnabled(true);
    robotState.setMode(RobotState.Mode.ENABLED_AUTO);

    Logger.recordOutput("Robot/Mode", "AUTO");
    SmartLogger.logConsole(">>> AUTONOMOUS MODE STARTED (no autos in drive-only bring-up) <<<", "Auto Start", 15);
  }

  @Override
  public void teleopInit() {
    if (robotState == null || robotContainer == null) {
      SmartLogger.logConsoleError("teleopInit skipped - robot failed to initialize");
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

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
    if (robotState != null) {
      robotState.setMode(RobotState.Mode.TEST);
    }

    Logger.recordOutput("Robot/Mode", "TEST");
    SmartLogger.logConsole("TEST mode started");
  }

  @Override
  public void simulationInit() {
    Logger.recordOutput("Robot/Mode", "SIMULATION");
    SmartLogger.logConsole("Simulation mode started");
  }

  // Returns false during the first 30 seconds of real-robot operation to suppress
  // hardware fault alerts that fire spuriously during boot and brownout recovery.
  public static boolean showHardwareAlerts() {
    return !RobotController.isBrownedOut() && Timer.getTimestamp() > 30.0;
  }
}

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.util.SmartLogger;

// Blinkin PWM LED controller. Note: PWM actuators are disabled by RoboRIO safety during robot-disabled
// mode, so LED patterns only take effect when the robot is enabled (teleop/auto).
public class LEDSubsystem extends SubsystemBase {
  private final Spark blinkin;
  private final RobotState robotState;
  private final Timer blinkTimer = new Timer();

  // Seconds per blink half-cycle (on -> off -> on = 2x this)
  private static final double BLINK_PERIOD_SEC = 0.4;

  public static class Pattern {
    public static final double BLUE   =  0.87;
    public static final double RED    =  0.61;
    public static final double ORANGE =  0.65;
    public static final double GOLD   =  0.67;
    public static final double GREEN  =  0.77;
    public static final double WHITE  =  0.93;
    public static final double LAVA   = -0.39;
    public static final double OFF    =  0.99;
  }

  public LEDSubsystem(RobotState robotState) {
    this.robotState = robotState;
    this.blinkin = new Spark(Constants.BLINKIN_PWM_PORT);
    blinkTimer.start();
    SmartLogger.logConsole("Blinkin LED initialized on PWM port " + Constants.BLINKIN_PWM_PORT, "LED");
  }

  // Manual override - use for testing only
  public void setPattern(double sparkValue) {
    blinkin.set(sparkValue);
  }

  @Override
  public void periodic() {
    blinkin.set(choosePattern());
  }

  // Returns the Blinkin value for the current robot state:
  // disabled -> LAVA, auto -> blinking alliance color, teleop -> solid alliance color.
  private double choosePattern() {
    if (!DriverStation.isEnabled()) {
      return Pattern.LAVA; // PWM is off during disabled; this is a no-op but keeps state clean
    }

    double allianceColor =
        robotState.getAlliance() == DriverStation.Alliance.Red ? Pattern.RED : Pattern.BLUE;

    if (DriverStation.isAutonomousEnabled()) {
      // Blink during auto so the drive team can see auto is running
      return blinkOn() ? allianceColor : Pattern.OFF;
    }

    return allianceColor;
  }

  // Returns true during the "on" half of the blink cycle
  private boolean blinkOn() {
    return (blinkTimer.get() % (BLINK_PERIOD_SEC * 2)) < BLINK_PERIOD_SEC;
  }
}

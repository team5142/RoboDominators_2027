package frc.robot.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.telemetry.Telemetry;

/*
 * Unified logging utility - routes to the console (System.out) or to WPILib Telemetry.
 * Console output is controlled by configure(); Telemetry is always on.
 *
 * Telemetry publishes to NetworkTables under /Telemetry, so AdvantageScope or Elastic
 * can show the values live. (In 2026 this went to AdvantageKit's Logger; AdvantageKit
 * is not in the 2027 build yet.)
 */
public class SmartLogger {

  private static boolean s_consoleEnabled = true;

  // Configure console logging (Telemetry always logs regardless)
  public static void configure(boolean enableConsole) {
    s_consoleEnabled = enableConsole;

    String configMessage = "Console: " + (s_consoleEnabled ? "ENABLED" : "DISABLED") + "\n" +
                          "Telemetry: ALWAYS ENABLED";
    logConsole(configMessage, "SmartLogger Config");
  }
  
  // Console logging (controlled by flag)
  public static void logConsole(String message) {
    if (s_consoleEnabled) System.out.println(message);
  }
  public static void logConsole(Boolean message) {
    if (s_consoleEnabled) System.out.println(message);
  }
  public static void logConsole(String message, String sectionHeader) {
    logConsole(message, sectionHeader, 10);
  }
  
  public static void logConsole(String message, String sectionHeader, int equalsCount) {
    if (!s_consoleEnabled) return;
    // Use chars array fill to avoid String.repeat() allocation on every call
    char[] dashes = new char[equalsCount];
    java.util.Arrays.fill(dashes, '=');
    String eq = new String(dashes);
    System.out.println(eq + " " + sectionHeader + " " + eq);
    System.out.println(message);
  }
  
  public static void logConsoleError(String message) {
    System.err.println(message); // Always print errors regardless of s_consoleEnabled
  }
  
  // Replay logging (ALWAYS logs to Telemetry - no flag check!)
  public static void logReplay(String key, String value) {
    Telemetry.log(key, value);
  }
  
  public static void logReplay(String key, double value) {
    Telemetry.log(key, value);
  }
  
  public static void logReplay(String key, boolean value) {
    Telemetry.log(key, value);
  }
  
  public static void logReplay(String key, Pose2d value) {
    Telemetry.log(key, value);
  }
  
  public static void logReplay(String key, Pose3d value) {
    Telemetry.log(key, value);
  }
  
  public static void logReplay(String key, double[] value) {
    Telemetry.log(key, value);
  }

  public static String formatPose(Pose2d pose) {
    if (pose == null) return "(null)";
    return String.format("(%.2fm, %.2fm, %.1f deg)",
        pose.getX(),
        pose.getY(),
        pose.getRotation().getDegrees());
  }
}

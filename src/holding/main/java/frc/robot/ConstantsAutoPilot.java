/*
 * PARKED: this block was cut out of Constants.java during the 2027 drive-only bring-up,
 * because it needs the AutoPilot library, which is not in the build yet. To bring it
 * back, paste the AutoPilotConstants class below inside the Constants class again, and
 * re-add these three imports at the top of Constants.java:
 *
 *   import com.therekrab.autopilot.APConstraints;
 *   import com.therekrab.autopilot.APProfile;
 *   import com.therekrab.autopilot.Autopilot;
 */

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

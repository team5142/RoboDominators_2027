package frc.robot.util;

import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import frc.robot.Constants;

// Shared field math. Poses are authored on the blue alliance side;
// red alliance poses are a 180 degree rotation around the field center.
public final class FieldUtil {
  private FieldUtil() {}

  // 2026 coordinates only (origin at the blue corner) - see Constants.Field.USE_2026_FIELD_COORDINATES.
  public static Pose2d mirrorPoseForRed(Pose2d bluePose) {
    return new Pose2d(
        Constants.Field.FIELD_LENGTH_METERS - bluePose.getX(),
        Constants.Field.FIELD_WIDTH_METERS - bluePose.getY(),
        bluePose.getRotation().plus(Rotation2d.fromDegrees(180.0)));
  }

  /*
   * The field angle that points downfield (away from our driver station). The gyro
   * heading and the stick's "forward" direction are both set to this when the robot
   * faces downfield, which is what makes pushing the stick forward drive downfield.
   *
   * Which angle that is depends on the field coordinates we use:
   *   2026 coordinates (+X toward red):  blue = 0 deg,   red = 180 deg
   *   2027 coordinates (+X toward blue): blue = 180 deg, red = 0 deg
   */
  public static Rotation2d downfieldAngle(Alliance alliance) {
    boolean towardPlusX = Constants.Field.USE_2026_FIELD_COORDINATES
        ? alliance == Alliance.BLUE
        : alliance == Alliance.RED;
    return towardPlusX ? Rotation2d.ZERO : Rotation2d.k180deg;
  }
}

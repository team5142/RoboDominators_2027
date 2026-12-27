package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import frc.robot.Constants;
import org.junit.jupiter.api.Test;

/*
 * Checks the conversion between the QuestNav app's field frame (2026: origin at the blue
 * corner, +X toward red) and our 2027 robot frame (origin at field center, +X toward blue).
 * If this math were wrong, the Pigeon would be seeded with a wrong heading and
 * field-centric driving could run backward.
 */
class QuestNavFieldFrameTest {

  private static final double DELTA = 1e-9;
  private static final double HALF_LENGTH = Constants.Field.FIELD_LENGTH_METERS / 2.0;
  private static final double HALF_WIDTH = Constants.Field.FIELD_WIDTH_METERS / 2.0;

  @Test
  void blueRobotFacingDownfieldStaysOnBlueSideFacingDownfield() {
    // 2026 frame: 1 m in front of the blue wall, facing red (0 deg = downfield for blue)
    Pose3d questFrame = new Pose3d(1.0, 2.0, 0.5, new Rotation3d(0, 0, 0));

    Pose3d robotFrame = QuestNavSubsystem.halfTurnAroundFieldCenter(questFrame);

    // 2027 frame: +X points toward blue, so the blue side has large positive X,
    // and downfield for blue is 180 deg.
    assertEquals(HALF_LENGTH - 1.0, robotFrame.getX(), DELTA);
    assertEquals(HALF_WIDTH - 2.0, robotFrame.getY(), DELTA);
    assertEquals(0.5, robotFrame.getZ(), DELTA);
    assertEquals(180.0, Math.abs(Math.toDegrees(robotFrame.getRotation().getZ())), DELTA);
  }

  @Test
  void fieldCenterStaysAtOrigin() {
    Pose3d center2026 = new Pose3d(HALF_LENGTH, HALF_WIDTH, 0, new Rotation3d(0, 0, Math.toRadians(90)));

    Pose3d center2027 = QuestNavSubsystem.halfTurnAroundFieldCenter(center2026);

    assertEquals(0.0, center2027.getX(), DELTA);
    assertEquals(0.0, center2027.getY(), DELTA);
    assertEquals(-90.0, Math.toDegrees(center2027.getRotation().getZ()), DELTA);
  }

  @Test
  void convertingTwiceGivesBackTheOriginalPose() {
    Pose3d original = new Pose3d(3.2, 5.1, 0.4, new Rotation3d(0, 0, Math.toRadians(37)));

    Pose3d roundTrip = QuestNavSubsystem.halfTurnAroundFieldCenter(
        QuestNavSubsystem.halfTurnAroundFieldCenter(original));

    assertEquals(original.getX(), roundTrip.getX(), DELTA);
    assertEquals(original.getY(), roundTrip.getY(), DELTA);
    assertEquals(original.getRotation().getZ(), roundTrip.getRotation().getZ(), 1e-9);
  }
}

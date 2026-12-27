package frc.robot.subsystems;

import static frc.robot.Constants.Swerve.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.framework.RobotBase;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.telemetry.Telemetry;

import frc.robot.util.SmartLogger;

// Pigeon2 IMU for robot heading. Provides yaw/pitch/roll and always-available heading
// (does not lose tracking like QuestNav during power cycles).
public class GyroSubsystem extends SubsystemBase {
  private final Pigeon2 pigeon;

  public GyroSubsystem() {
    pigeon = new Pigeon2(PIGEON_CAN_ID, new CANBus(CAN_BUS_NAME));
    pigeon.reset();
    SmartLogger.logConsole("Pigeon2 initialized on CAN ID: " + PIGEON_CAN_ID, "Gyro");
  }

  @Override
  public void periodic() {
    Rotation2d rotation = getRotation();
    
    Telemetry.log("Gyro/Rotation", rotation);
    Telemetry.log("Gyro/RotationDegrees", rotation.getDegrees());
    Telemetry.log("Gyro/RotationRadians", rotation.getRadians());
    Telemetry.log("Gyro/PigeonYawDegrees", pigeon.getYaw().getValueAsDouble());
    Telemetry.log("Gyro/PigeonPitchDegrees", getPitchDegrees());
    Telemetry.log("Gyro/PigeonRollDegrees", getRollDegrees());
  }

  // Get current heading from Pigeon2.
  public Rotation2d getRotation() {
    return Rotation2d.fromDegrees(pigeon.getYaw().getValueAsDouble());
  }

  public double getPitchDegrees() {
    return pigeon.getPitch().getValueAsDouble();
  }

  public double getRollDegrees() {
    return pigeon.getRoll().getValueAsDouble();
  }

  // Reset heading to zero. Logs to AKit and console.
  public void resetHeading() {
    pigeon.reset();
    
    if (RobotBase.isAutonomous()) {
      Telemetry.log("Gyro/HeadingReset/Auto", true);
      SmartLogger.logConsole("Pigeon reset in AUTONOMOUS mode", "Gyro");
    } else {
      Telemetry.log("Gyro/HeadingReset/Teleop", true);
      SmartLogger.logConsole("Pigeon reset in TELEOP mode", "Gyro");
    }
    
    Telemetry.log("Gyro/HeadingReset", true);
  }

  // Set heading to a specific angle in degrees.
  public void setHeading(double angleDegrees) {
    pigeon.setYaw(angleDegrees);
    Telemetry.log("Gyro/HeadingSet", angleDegrees);
  }
}
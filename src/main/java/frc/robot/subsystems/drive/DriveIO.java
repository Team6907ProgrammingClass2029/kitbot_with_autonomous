package frc.robot.subsystems.drive;

public interface DriveIO {
  class DriveIOInputs {
    public double leftVolts = 0.0;
    public double rightVolts = 0.0;
  }

  default void updateInputs(DriveIOInputs inputs) {
  }

  default void setInputDeadbandEnabled(boolean enabled) {
  }

  default void arcadeDrive(double forward, double rotation) {
  }

  default void arcadeDrive(double forward, double rotation, boolean squareInputs) {
    arcadeDrive(forward, rotation);
  }

  default void tankDriveVolts(double leftVolts, double rightVolts) {
  }

  default void stop() {
  }
}

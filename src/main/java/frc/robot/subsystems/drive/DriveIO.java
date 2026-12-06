package frc.robot.subsystems.drive;

public interface DriveIO {
  class DriveIOInputs {
    public double leftVolts = 0.0;
    public double rightVolts = 0.0;
  }

  default void updateInputs(DriveIOInputs inputs) {
  }

  default void arcadeDrive(double forward, double rotation) {
  }

  default void stop() {
  }
}
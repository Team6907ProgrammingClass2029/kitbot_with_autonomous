package frc.robot.subsystems.drive;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {

  private final DriveIO m_io;
  private final DriveIO.DriveIOInputs m_inputs = new DriveIO.DriveIOInputs();

  public DriveSubsystem(DriveIO io) {
    m_io = io;
  }

  public void setInputDeadbandEnabled(boolean enabled) {
    m_io.setInputDeadbandEnabled(enabled);
  }

  public void arcadeDrive(double forward, double rotation) {
    m_io.arcadeDrive(forward, rotation);
  }

  public void arcadeDrive(double forward, double rotation, boolean squareInputs) {
    m_io.arcadeDrive(forward, rotation, squareInputs);
  }

  public void tankDriveVolts(double leftVolts, double rightVolts) {
    m_io.tankDriveVolts(leftVolts, rightVolts);
  }

  public void stop() {
    m_io.stop();
  }

  public Command arcadeDriveCommand(DoubleSupplier forward, DoubleSupplier rotation) {
    return runEnd(
        () -> arcadeDrive(forward.getAsDouble(), rotation.getAsDouble()),
        this::stop);
  }

  public Command turnOpenLoop(double rotation, double seconds) {
    return runEnd(
        () -> arcadeDrive(0.0, rotation),
        this::stop)
        .withTimeout(seconds);
  }

  public Command driveForwardOpenLoop(double speed, double seconds) {
    return runEnd(
        () -> arcadeDrive(speed, 0.0),
        this::stop)
        .withTimeout(seconds);
  }

  @Override
  public void periodic() {
    m_io.updateInputs(m_inputs);
  }
}

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {

  private final DriveIO m_io;
  private final DriveIO.DriveIOInputs m_inputs = new DriveIO.DriveIOInputs();

  public DriveSubsystem() {
    this(new DriveIOReal());
  }

  public DriveSubsystem(DriveIO io) {
    m_io = io;
  }

  public Command exampleMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          /* one-time action goes here */
        });
  }

  public void arcadeDrive(double forward, double rotation) {
    m_io.arcadeDrive(forward, rotation);
  }

  public void stop() {
    m_io.stop();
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

  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    m_io.updateInputs(m_inputs);
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
package frc.robot.commands;

import frc.robot.subsystems.DriveSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public final class Autos {
  public static Command auto(DriveSubsystem drive) {
    return Commands.sequence(
        // drive.driveForwardOpenLoop(0.6, 2.0),
        // drive.turnOpenLoop(0.6, 1.0),
        // drive.driveForwardOpenLoop(0.6, 1.5)
        );
  }

  private Autos() {
    throw new UnsupportedOperationException("This is a utility class!");
  }
}

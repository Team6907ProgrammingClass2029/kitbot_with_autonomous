// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ExampleSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;

public final class Autos {
  /** Example static factory for an autonomous command. */
  public static Command exampleAuto(DriveSubsystem drive) {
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

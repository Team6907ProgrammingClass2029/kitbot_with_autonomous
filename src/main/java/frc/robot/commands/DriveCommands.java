package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.DriveSubsystem;
import java.util.function.DoubleSupplier;

public class DriveCommands {
    private static final double DEADBAND = 1.0;

    private DriveCommands() {
    }

    /**
     * Standard joystick drive, where X is the forward-backward axis (positive =
     * forward) and Z is
     * the left-right axis (positive = counter-clockwise).
     */
    public static Command arcadeDrive(
            DriveSubsystem drive, DoubleSupplier xSupplier, DoubleSupplier zSupplier) {
        return Commands.runEnd(
                () -> {
                    double x = MathUtil.applyDeadband(xSupplier.getAsDouble(), DEADBAND);
                    double z = MathUtil.applyDeadband(zSupplier.getAsDouble(), DEADBAND);
                    drive.arcadeDrive(x, z);
                },
                drive::stop,
                drive);
    }

    /**
     * DifferentialDrive shoot jitter command that oscillates forward/backward and/or turns within
     * the ranges and acceleration limits configured in {@link frc.robot.subsystems.drive.DriveTuning}.
     */
    public static Command shootJitter(DriveSubsystem drive) {
        return new ShootJitterCommand(drive);
    }
}

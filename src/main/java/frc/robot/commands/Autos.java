package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;

public final class Autos {
  public enum StartSide {
    LEFT, RIGHT
  }

  private static final LoggedTunableNumber planBSpeedPercent = tune("SpeedPercent", 50.0);

  private static final LoggedTunableNumber shootSeconds = tune("ShootSeconds", 12.0);
  private static final LoggedTunableNumber turnToBumperSeconds = tune("TurnToBumperSeconds", 1.85);
  private static final LoggedTunableNumber turnToBumperSpeed = tune("TurnToBumperSpeedPercent", 50.0);
  private static final LoggedTunableNumber crossBumperSeconds = tune("CrossBumperSeconds", 2.3);
  private static final LoggedTunableNumber crossBumperSpeed = tune("CrossBumperSpeedPercent", 80.0);
  private static final LoggedTunableNumber turnToCenterSeconds = tune("TurnToCenterSeconds", 0.55);
  private static final LoggedTunableNumber turnToCenterSpeed = tune("TurnToCenterSpeedPercent", 50.0);
  private static final LoggedTunableNumber driveToCenterSeconds = tune("DriveToCenterSeconds", 1.5);
  private static final LoggedTunableNumber driveToCenterSpeed = tune("DriveToCenterSpeedPercent", 80.0);

  private static LoggedTunableNumber tune(String key, double value) {
    return new LoggedTunableNumber("Auto/PlanB/" + key, value);
  }

  private Autos() {
  }

  private static Command shootWithJitter(
      DriveSubsystem drive, Superstructure superstructure, double seconds) {
    return superstructure.launchNearHub().withTimeout(seconds).deadlineFor(DriveCommands.shootJitter(drive));
  }

  public static Command centerPreload(DriveSubsystem drive, Superstructure superstructure) {
    return shootWithJitter(drive, superstructure, 20.0).withName("Plan A - Center Preload");
  }

  public static Command nearHubIntake(
      DriveSubsystem drive, Superstructure superstructure, StartSide side) {
    return Commands.defer(() -> planB(drive, superstructure, side), Set.of(drive, superstructure))
        .withName("Plan B - Near Hub " + (side == StartSide.RIGHT ? "Right" : "Left"));
  }

  private static Command planB(DriveSubsystem drive, Superstructure superstructure, StartSide side) {
    // Match the driver controls: stick forward is negative Y, left turn is
    // positive.
    double towardCenter = side == StartSide.RIGHT ? 1.0 : -1.0;
    Command path = Commands.sequence(
        planBDrive(drive, 0.0, -towardCenter, turnToBumperSpeed, turnToBumperSeconds.get()),
        planBDrive(drive, -1.0, 0.0, crossBumperSpeed, crossBumperSeconds.get()),
        planBDrive(drive, 0.0, towardCenter, turnToCenterSpeed, turnToCenterSeconds.get()),
        planBDrive(drive, -1.0, 0.0, driveToCenterSpeed, driveToCenterSeconds.get()),
        drive.run(drive::stop))
        .beforeStarting(() -> drive.setInputDeadbandEnabled(false))
        .finallyDo(() -> {
          drive.stop();
          drive.setInputDeadbandEnabled(true);
        });
    double seconds = shootSeconds.get();
    return Commands.sequence(
        seconds > 0.0 ? shootWithJitter(drive, superstructure, seconds) : Commands.none(),
        Commands.parallel(superstructure.intake(), path));
  }

  private static Command planBDrive(
      DriveSubsystem drive, double forward, double turn, LoggedTunableNumber speed, double seconds) {
    if (seconds <= 0.0)
      return Commands.none();
    return drive.run(() -> {
      double scale = MathUtil.clamp(planBSpeedPercent.get(), 0.0, 100.0) / 100.0
          * MathUtil.clamp(speed.get(), 0.0, 100.0) / 100.0;
      drive.arcadeDrive(forward * scale, turn * scale, false);
    }).withTimeout(seconds).finallyDo(drive::stop);
  }
}

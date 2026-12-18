package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.util.LoggedTunableNumber;
import java.util.Set;

public final class Autos {
  private static final LoggedTunableNumber startDelay = tune("StartDelaySeconds", 0.0);
  private static final LoggedTunableNumber backupVolts = tune("BackupVolts", -4.0);
  private static final LoggedTunableNumber backupSeconds = tune("BackupSeconds", 0.75);
  private static final LoggedTunableNumber leftTrim = tune("LeftTrim", 1.0);
  private static final LoggedTunableNumber rightTrim = tune("RightTrim", 1.0);
  private static final LoggedTunableNumber spinupSeconds = tune("SpinupSeconds", 1.2);
  private static final LoggedTunableNumber feedSeconds = tune("FeedSeconds", 0.35);
  private static final LoggedTunableNumber pauseSeconds = tune("PauseSeconds", 0.25);
  private static final LoggedTunableNumber shootSeconds = tune("ShootSeconds", 7.5);
  private static final LoggedTunableNumber wiggleVolts = tune("WiggleVolts", 2.5);
  private static final LoggedTunableNumber wiggleForwardVolts = tune("WiggleForwardVolts", 1.8);
  private static final LoggedTunableNumber wigglePeriodSeconds = tune("WigglePeriodSeconds", 0.50);
  private static final LoggedTunableNumber clearVolts = tune("ClearVolts", 3.5);
  private static final LoggedTunableNumber clearSeconds = tune("ClearSeconds", 0.60);

  private Autos() {
  }

  private static LoggedTunableNumber tune(String key, double value) {
    return new LoggedTunableNumber("Auto/PlanA/" + key, value);
  }

  /** Start centered on the hub with the launcher aimed at the opening. */
  public static Command centerPreload(DriveSubsystem drive, Superstructure superstructure) {
    // Publish the settings at robot startup, then sample them once at each
    // autonomous enable.
    return Commands.defer(
        () -> {
          double spinup = Math.max(0.0, spinupSeconds.get());
          Command shoot = superstructure
              .launchPulsed(spinup, feedSeconds.get(), pauseSeconds.get())
              .withTimeout(spinup + shootSeconds.get());
          return Commands.sequence(
              drive.run(drive::stop).withTimeout(startDelay.get()),
              retreat(drive, backupVolts.get(), backupSeconds.get()),
              drive.run(drive::stop).withTimeout(0.15),
              shoot.deadlineFor(shootWiggle(drive, spinup)),
              retreat(drive, clearVolts.get(), clearSeconds.get()));
        },
        Set.of(drive, superstructure))
        .withTimeout(19.5)
        .finallyDo(() -> {
          drive.stop();
          superstructure.stopAll();
        })
        .withName("Plan A - Center Preload");
  }

  private static Command shootWiggle(DriveSubsystem drive, double spinup) {
    double turnPeak = MathUtil.clamp(wiggleVolts.get(), 0.0, 3.0);
    double forwardPeak = MathUtil.clamp(wiggleForwardVolts.get(), 0.0, 2.0);
    double period = MathUtil.clamp(wigglePeriodSeconds.get(), 0.3, 0.8);
    Timer timer = new Timer();
    return drive.startRun(
        timer::restart,
        () -> {
          double elapsed = timer.get() - spinup;
          if (elapsed < 0.0) {
            drive.stop();
            return;
          }
          // Rock forward and back once for every two left-right cycles.
          double phase = 2.0 * Math.PI * elapsed / period;
          double turn = turnPeak * Math.cos(phase);
          double forward = forwardPeak * Math.cos(phase / 2.0);
          drive.tankDriveVolts(forward + turn, forward - turn);
        })
        .finallyDo(drive::stop);
  }

  private static Command retreat(DriveSubsystem drive, double volts, double seconds) {
    if (seconds <= 0.0) {
      return Commands.none();
    }
    double left = trimmedVolts(volts, leftTrim.get());
    double right = trimmedVolts(volts, rightTrim.get());
    Timer timer = new Timer();
    return drive.startRun(
        timer::restart,
        () -> {
          double ramp = Math.min(timer.get() / 0.35, 1.0);
          drive.tankDriveVolts(left * ramp, right * ramp);
        })
        .until(() -> timer.hasElapsed(Math.min(seconds, 1.5)))
        .finallyDo(drive::stop);
  }

  private static double trimmedVolts(double volts, double trim) {
    return MathUtil.clamp(volts * MathUtil.clamp(trim, 0.9, 1.1), -5.0, 5.0);
  }
}

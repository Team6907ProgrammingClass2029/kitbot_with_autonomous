package frc.robot.commands;

import edu.wpi.first.math.MathSharedStore;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveSubsystem;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public final class DriveCommands {
  private DriveCommands() {}

  public static boolean sticksCentered(double forward, double turn) {
    return Math.abs(forward) <= DriveConstants.kJoystickDeadband
        && Math.abs(turn) <= DriveConstants.kJoystickDeadband;
  }

  /** Manual arcade drive with independent forward and turn ramps. */
  public static Command arcadeDrive(
      DriveSubsystem drive, DoubleSupplier forward, DoubleSupplier turn, BooleanSupplier slowMode) {
    var forwardAxis = new DriveAxis(
        DriveConstants.kForwardExponent, DriveConstants.kSlowForwardExponent,
        DriveConstants.kForwardSlewRate, DriveConstants.kSlowForwardScale);
    var turnAxis = new DriveAxis(
        DriveConstants.kTurnExponent, DriveConstants.kSlowTurnExponent,
        DriveConstants.kTurnSlewRate, DriveConstants.kSlowTurnScale);
    return new FunctionalCommand(
        () -> {
          // Apply the joystick deadband only once, before shaping the inputs.
          drive.setInputDeadbandEnabled(false);
          forwardAxis.reset();
          turnAxis.reset();
        },
        () -> {
          boolean slow = slowMode.getAsBoolean();
          double speed = forwardAxis.calculate(forward.getAsDouble(), slow, 1.0);
          double turnScale = MathUtil.interpolate(
              1.0, DriveConstants.kFullSpeedTurnScale, Math.abs(speed));
          double rotation = turnAxis.calculate(turn.getAsDouble(), slow, turnScale);
          drive.arcadeDrive(speed, rotation, false);
        },
        interrupted -> {
          drive.stop();
          drive.setInputDeadbandEnabled(true);
        },
        () -> false,
        drive);
  }

  private static final class DriveAxis {
    private final double exponent;
    private final double slowExponent;
    private final double slewRate;
    private final double slowScale;
    private double output;
    private double lastTime;

    DriveAxis(double exponent, double slowExponent, double slewRate, double slowScale) {
      this.exponent = exponent;
      this.slowExponent = slowExponent;
      this.slewRate = slewRate;
      this.slowScale = slowScale;
    }

    void reset() {
      output = 0.0;
      lastTime = MathSharedStore.getTimestamp();
    }

    double calculate(double input, boolean slow, double scale) {
      double now = MathSharedStore.getTimestamp();
      double dt = now - lastTime;
      lastTime = now;
      double axis = MathUtil.applyDeadband(input, DriveConstants.kJoystickDeadband);
      if (axis == 0.0 || axis * output < 0.0) {
        output = 0.0;
        return output;
      }

      double magnitude = Math.abs(axis);
      double target = Math.pow(magnitude, exponent);
      double cap = scale;
      if (slow) {
        target = Math.min(target, slowScale * Math.pow(magnitude, slowExponent));
        // Only ease down an existing overspeed. Starts from rest use the slow cap immediately.
        double drop = (1.0 - slowScale) * dt / DriveConstants.kSlowEntrySeconds;
        cap = Math.max(scale * slowScale, Math.abs(output) - drop);
      }
      double step = slewRate * dt;
      double ramped = MathUtil.clamp(target * scale, Math.abs(output) - step, Math.abs(output) + step);
      output = Math.copySign(Math.min(ramped, cap), axis);
      return output;
    }
  }

  public static Command shootJitter(DriveSubsystem drive) {
    return new ShootJitterCommand(drive);
  }
}

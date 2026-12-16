package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.DriveTuning;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * DifferentialDrive shoot jitter command modeled after {@code AutoCommandFactory.withShake} in
 * {@code c2026_tectonic_teal}.
 *
 * <p>Periodically samples a new random forward/backward offset and turning angle offset around the
 * starting shooting pose, then tracks those targets with acceleration-limited trapezoid profiles on
 * DifferentialDrive's linear and angular axes.
 */
public class ShootJitterCommand extends Command {
  private static final double DEFAULT_DT_SECONDS = 0.02;
  private static final double MAX_DT_SECONDS = 0.1;
  private static final double EPSILON = 1e-4;

  private final DriveSubsystem drive;
  private final BooleanSupplier enabledSupplier;
  private final DoubleSupplier intervalSecondsSupplier;
  private final DoubleSupplier forwardDistanceMetersSupplier;
  private final DoubleSupplier turnRangeDegSupplier;
  private final DoubleSupplier linearAccelerationMps2Supplier;
  private final DoubleSupplier angularAccelerationDegPerSec2Supplier;
  private final DoubleSupplier maxLinearSpeedMpsSupplier;
  private final DoubleSupplier maxAngularSpeedDegPerSecSupplier;
  private final DoubleSupplier randomSupplier;
  private final DoubleSupplier timestampSecondsSupplier;

  private boolean shakeTimerRunning = false;
  private double shakeStartTimestamp = 0.0;
  private double lastTimestampSeconds = 0.0;

  private double latestShakeForwardMeters = 0.0;
  private double latestShakeTurnDeg = 0.0;

  private TrapezoidProfile.State forwardState = new TrapezoidProfile.State(0.0, 0.0);
  private TrapezoidProfile.State turnState = new TrapezoidProfile.State(0.0, 0.0);

  private TrapezoidProfile forwardProfile = null;
  private TrapezoidProfile turnProfile = null;
  private double cachedMaxLinearSpeed = Double.NaN;
  private double cachedLinearAccel = Double.NaN;
  private double cachedMaxAngularSpeed = Double.NaN;
  private double cachedAngularAccel = Double.NaN;

  public ShootJitterCommand(DriveSubsystem drive) {
    this(
        drive,
        DriveTuning::isShootJitterEnabled,
        DriveTuning.SHOOT_JITTER_INTERVAL_SECONDS,
        DriveTuning.SHOOT_JITTER_FORWARD_DISTANCE_METERS,
        DriveTuning.SHOOT_JITTER_TURN_RANGE_DEG,
        DriveTuning.SHOOT_JITTER_LINEAR_ACCELERATION_MPS2,
        DriveTuning.SHOOT_JITTER_ANGULAR_ACCELERATION_DEG_PER_SEC2,
        DriveTuning.SHOOT_JITTER_MAX_LINEAR_SPEED_MPS,
        DriveTuning.SHOOT_JITTER_MAX_ANGULAR_SPEED_DEG_PER_SEC,
        Math::random,
        Timer::getFPGATimestamp);
  }

  ShootJitterCommand(
      DriveSubsystem drive,
      BooleanSupplier enabledSupplier,
      DoubleSupplier intervalSecondsSupplier,
      DoubleSupplier forwardDistanceMetersSupplier,
      DoubleSupplier turnRangeDegSupplier,
      DoubleSupplier linearAccelerationMps2Supplier,
      DoubleSupplier angularAccelerationDegPerSec2Supplier,
      DoubleSupplier maxLinearSpeedMpsSupplier,
      DoubleSupplier maxAngularSpeedDegPerSecSupplier,
      DoubleSupplier randomSupplier,
      DoubleSupplier timestampSecondsSupplier) {
    this.drive = drive;
    this.enabledSupplier = enabledSupplier;
    this.intervalSecondsSupplier = intervalSecondsSupplier;
    this.forwardDistanceMetersSupplier = forwardDistanceMetersSupplier;
    this.turnRangeDegSupplier = turnRangeDegSupplier;
    this.linearAccelerationMps2Supplier = linearAccelerationMps2Supplier;
    this.angularAccelerationDegPerSec2Supplier = angularAccelerationDegPerSec2Supplier;
    this.maxLinearSpeedMpsSupplier = maxLinearSpeedMpsSupplier;
    this.maxAngularSpeedDegPerSecSupplier = maxAngularSpeedDegPerSecSupplier;
    this.randomSupplier = randomSupplier;
    this.timestampSecondsSupplier = timestampSecondsSupplier;
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    resetState();
    lastTimestampSeconds = timestampSecondsSupplier.getAsDouble();
    Logger.recordOutput("Commands/ShootJitter/Active", true);
  }

  @Override
  public void execute() {
    double now = timestampSecondsSupplier.getAsDouble();
    double dt = now - lastTimestampSeconds;
    lastTimestampSeconds = now;
    if (!Double.isFinite(dt) || dt <= 0.0 || dt > MAX_DT_SECONDS) {
      dt = DEFAULT_DT_SECONDS;
    }

    boolean enabled = enabledSupplier.getAsBoolean();
    Logger.recordOutput("Commands/ShootJitter/Enabled", enabled);
    if (!enabled) {
      resetState();
      drive.stop();
      logOutputs(0.0, 0.0);
      return;
    }

    double intervalSeconds = sanitizePositive(intervalSecondsSupplier.getAsDouble());
    double forwardMagnitude = sanitizePositive(forwardDistanceMetersSupplier.getAsDouble());
    double turnRangeDeg = sanitizePositive(turnRangeDegSupplier.getAsDouble());
    double linearAccel = sanitizePositive(linearAccelerationMps2Supplier.getAsDouble());
    double angularAccel = sanitizePositive(angularAccelerationDegPerSec2Supplier.getAsDouble());
    double maxLinearSpeed = sanitizePositive(maxLinearSpeedMpsSupplier.getAsDouble());
    double maxAngularSpeed = sanitizePositive(maxAngularSpeedDegPerSecSupplier.getAsDouble());

    // Mirror c2026_tectonic_teal AutoCommandFactory.withShake: hold base pose on start, then pick
    // a new random target in [-magnitude, +magnitude] each interval.
    if (shakeTimerRunning && intervalSeconds > EPSILON && (now - shakeStartTimestamp) >= intervalSeconds) {
      latestShakeForwardMeters =
          forwardMagnitude > EPSILON
              ? randomSupplier.getAsDouble() * 2.0 * forwardMagnitude - forwardMagnitude
              : 0.0;
      latestShakeTurnDeg =
          turnRangeDeg > EPSILON
              ? randomSupplier.getAsDouble() * 2.0 * turnRangeDeg - turnRangeDeg
              : 0.0;
      shakeStartTimestamp = now;
    } else if (!shakeTimerRunning) {
      latestShakeForwardMeters = 0.0;
      latestShakeTurnDeg = 0.0;
      shakeStartTimestamp = now;
      shakeTimerRunning = true;
    }

    if (forwardMagnitude <= EPSILON) {
      latestShakeForwardMeters = 0.0;
    }
    if (turnRangeDeg <= EPSILON) {
      latestShakeTurnDeg = 0.0;
    }

    double forwardOutput =
        stepForwardProfile(dt, latestShakeForwardMeters, maxLinearSpeed, linearAccel);
    double rotationOutput =
        stepTurnProfile(dt, latestShakeTurnDeg, maxAngularSpeed, angularAccel);

    drive.arcadeDrive(forwardOutput, rotationOutput, false);
    logOutputs(forwardOutput, rotationOutput);
  }

  @Override
  public void end(boolean interrupted) {
    resetState();
    drive.stop();
    Logger.recordOutput("Commands/ShootJitter/Active", false);
    logOutputs(0.0, 0.0);
  }

  private double stepForwardProfile(
      double dt, double targetMeters, double maxLinearSpeed, double linearAccel) {
    if (maxLinearSpeed <= EPSILON || linearAccel <= EPSILON) {
      forwardState = new TrapezoidProfile.State(0.0, 0.0);
      return 0.0;
    }
    if (forwardProfile == null
        || Double.compare(maxLinearSpeed, cachedMaxLinearSpeed) != 0
        || Double.compare(linearAccel, cachedLinearAccel) != 0) {
      forwardProfile =
          new TrapezoidProfile(new TrapezoidProfile.Constraints(maxLinearSpeed, linearAccel));
      cachedMaxLinearSpeed = maxLinearSpeed;
      cachedLinearAccel = linearAccel;
    }
    forwardState =
        forwardProfile.calculate(dt, forwardState, new TrapezoidProfile.State(targetMeters, 0.0));
    return MathUtil.clamp(
        forwardState.velocity / DriveConstants.kMaxLinearSpeedMetersPerSec, -1.0, 1.0);
  }

  private double stepTurnProfile(
      double dt, double targetDeg, double maxAngularSpeed, double angularAccel) {
    if (maxAngularSpeed <= EPSILON || angularAccel <= EPSILON) {
      turnState = new TrapezoidProfile.State(0.0, 0.0);
      return 0.0;
    }
    if (turnProfile == null
        || Double.compare(maxAngularSpeed, cachedMaxAngularSpeed) != 0
        || Double.compare(angularAccel, cachedAngularAccel) != 0) {
      turnProfile =
          new TrapezoidProfile(new TrapezoidProfile.Constraints(maxAngularSpeed, angularAccel));
      cachedMaxAngularSpeed = maxAngularSpeed;
      cachedAngularAccel = angularAccel;
    }
    turnState = turnProfile.calculate(dt, turnState, new TrapezoidProfile.State(targetDeg, 0.0));
    return MathUtil.clamp(
        turnState.velocity / DriveConstants.kMaxAngularSpeedDegPerSec, -1.0, 1.0);
  }

  private void resetState() {
    shakeTimerRunning = false;
    shakeStartTimestamp = 0.0;
    latestShakeForwardMeters = 0.0;
    latestShakeTurnDeg = 0.0;
    forwardState = new TrapezoidProfile.State(0.0, 0.0);
    turnState = new TrapezoidProfile.State(0.0, 0.0);
  }

  private static double sanitizePositive(double value) {
    return Double.isFinite(value) ? Math.max(0.0, value) : 0.0;
  }

  private void logOutputs(double forwardOutput, double rotationOutput) {
    Logger.recordOutput("Commands/ShootJitter/ForwardTargetMeters", latestShakeForwardMeters);
    Logger.recordOutput("Commands/ShootJitter/ForwardPositionMeters", forwardState.position);
    Logger.recordOutput("Commands/ShootJitter/ForwardVelocityMps", forwardState.velocity);
    Logger.recordOutput("Commands/ShootJitter/ForwardOutput", forwardOutput);
    Logger.recordOutput("Commands/ShootJitter/TurnTargetDeg", latestShakeTurnDeg);
    Logger.recordOutput("Commands/ShootJitter/TurnPositionDeg", turnState.position);
    Logger.recordOutput("Commands/ShootJitter/TurnVelocityDegPerSec", turnState.velocity);
    Logger.recordOutput("Commands/ShootJitter/RotationOutput", rotationOutput);
  }
}

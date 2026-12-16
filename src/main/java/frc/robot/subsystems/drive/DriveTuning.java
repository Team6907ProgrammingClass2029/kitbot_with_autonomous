package frc.robot.subsystems.drive;

import frc.robot.util.LoggedTunableBoolean;
import frc.robot.util.LoggedTunableNumber;

/** Dashboard tuning interface for DifferentialDrive shoot jitter parameters. */
public final class DriveTuning {
  public static final LoggedTunableBoolean SHOOT_JITTER_ENABLED =
      new LoggedTunableBoolean("Drive/ShootJitter/Enabled", DriveConstants.kShootJitterEnabled);

  public static final LoggedTunableNumber SHOOT_JITTER_INTERVAL_SECONDS =
      new LoggedTunableNumber(
          "Drive/ShootJitter/IntervalSeconds", DriveConstants.kShootJitterIntervalSeconds);

  public static final LoggedTunableNumber SHOOT_JITTER_TURN_RANGE_DEG =
      new LoggedTunableNumber(
          "Drive/ShootJitter/TurnRangeDeg", DriveConstants.kShootJitterTurnRangeDeg);

  public static final LoggedTunableNumber SHOOT_JITTER_FORWARD_DISTANCE_METERS =
      new LoggedTunableNumber(
          "Drive/ShootJitter/ForwardDistanceMeters",
          DriveConstants.kShootJitterForwardDistanceMeters);

  public static final LoggedTunableNumber SHOOT_JITTER_LINEAR_ACCELERATION_MPS2 =
      new LoggedTunableNumber(
          "Drive/ShootJitter/LinearAccelerationMps2",
          DriveConstants.kShootJitterLinearAccelerationMps2);

  public static final LoggedTunableNumber SHOOT_JITTER_ANGULAR_ACCELERATION_DEG_PER_SEC2 =
      new LoggedTunableNumber(
          "Drive/ShootJitter/AngularAccelerationDegPerSec2",
          DriveConstants.kShootJitterAngularAccelerationDegPerSec2);

  public static final LoggedTunableNumber SHOOT_JITTER_MAX_LINEAR_SPEED_MPS =
      new LoggedTunableNumber(
          "Drive/ShootJitter/MaxLinearSpeedMps", DriveConstants.kShootJitterMaxLinearSpeedMps);

  public static final LoggedTunableNumber SHOOT_JITTER_MAX_ANGULAR_SPEED_DEG_PER_SEC =
      new LoggedTunableNumber(
          "Drive/ShootJitter/MaxAngularSpeedDegPerSec",
          DriveConstants.kShootJitterMaxAngularSpeedDegPerSec);

  private static boolean lastConstantShootJitterEnabled = DriveConstants.kShootJitterEnabled;

  private DriveTuning() {}

  /**
   * Returns whether shoot jitter is enabled. Respects both direct edits to {@link
   * DriveConstants#kShootJitterEnabled} and live dashboard toggles on {@link
   * #SHOOT_JITTER_ENABLED}.
   */
  public static boolean isShootJitterEnabled() {
    if (DriveConstants.kShootJitterEnabled != lastConstantShootJitterEnabled) {
      lastConstantShootJitterEnabled = DriveConstants.kShootJitterEnabled;
      SHOOT_JITTER_ENABLED.set(lastConstantShootJitterEnabled);
    }
    return SHOOT_JITTER_ENABLED.get();
  }
}

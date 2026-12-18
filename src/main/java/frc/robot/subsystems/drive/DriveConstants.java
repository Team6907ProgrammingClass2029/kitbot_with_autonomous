package frc.robot.subsystems.drive;

public final class DriveConstants {
  private DriveConstants() {
  }

  public static final int kLeftMasterCanId = 1;
  public static final int kLeftFollowerCanId = 2;
  public static final int kRightMasterCanId = 3;
  public static final int kRightFollowerCanId = 4; // TODO

  // Manual arcade drive. Slew rates are normalized output units per second.
  public static final double kJoystickDeadband = 0.08;
  public static final double kForwardExponent = 1.6;
  public static final double kTurnExponent = 1.8;
  public static final double kForwardSlewRate = 3.0;
  public static final double kTurnSlewRate = 5.0;
  public static final double kFullSpeedTurnScale = 0.55;
  public static final double kSlowForwardExponent = 1.25;
  public static final double kSlowTurnExponent = 1.30;
  public static final double kSlowEntrySeconds = 0.12;
  public static final double kSlowForwardScale = 0.40;
  public static final double kSlowTurnScale = 0.35;
  public static final double kSlowTriggerThreshold = 0.5;

  // Shoot jitter master switch: directly modify this boolean to enable or disable
  // shoot jitter
  public static boolean kShootJitterEnabled = true;

  // Shoot jitter default parameters for DifferentialDrive (modeled after
  // c2026_tectonic_teal withShake)
  // Interval in seconds between generating a new random jitter target
  // (c2026_tectonic_teal uses 1.0 s)
  public static final double kShootJitterIntervalSeconds = 0.4;
  // Random turning target range in degrees: [-range, +range] (0 disables turn
  // jitter)
  public static final double kShootJitterTurnRangeDeg = 10.0;
  // Random forward/backward target distance in meters: [-distance, +distance] (0
  // disables linear jitter)
  public static final double kShootJitterForwardDistanceMeters = 0.15;
  // Linear acceleration limit for forward/backward jitter in m/s^2
  public static final double kShootJitterLinearAccelerationMps2 = 20.0;
  // Angular acceleration limit for turning jitter in deg/s^2
  public static final double kShootJitterAngularAccelerationDegPerSec2 = 400.0;

  // Motion profile velocity limits & open-loop chassis speed scaling
  public static final double kShootJitterMaxLinearSpeedMps = 3.0;
  public static final double kShootJitterMaxAngularSpeedDegPerSec = 75.0;
  public static final double kMaxLinearSpeedMetersPerSec = 3.5;
  public static final double kMaxAngularSpeedDegPerSec = 240.0;
}

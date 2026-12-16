package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveIO;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.DriveTuning;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.Test;

class ShootJitterCommandTest {
  private static final double DT = 0.02;

  private static final class RecordingDriveIO implements DriveIO {
    double lastForward = 0.0;
    double lastRotation = 0.0;
    boolean lastSquareInputs = true;
    int arcadeCalls = 0;
    int stopCalls = 0;

    @Override
    public void arcadeDrive(double forward, double rotation, boolean squareInputs) {
      lastForward = forward;
      lastRotation = rotation;
      lastSquareInputs = squareInputs;
      arcadeCalls++;
    }

    @Override
    public void stop() {
      lastForward = 0.0;
      lastRotation = 0.0;
      stopCalls++;
    }
  }

  private static DoubleSupplier sequenceRandom(double... values) {
    AtomicInteger index = new AtomicInteger(0);
    return () -> values[index.getAndIncrement() % values.length];
  }

  @Test
  void disabledJitterStopsDriveAndNeverCommandsMotion() {
    RecordingDriveIO io = new RecordingDriveIO();
    DriveSubsystem drive = new DriveSubsystem(io);
    AtomicBoolean enabled = new AtomicBoolean(false);
    AtomicReference<Double> now = new AtomicReference<>(0.0);

    ShootJitterCommand cmd =
        new ShootJitterCommand(
            drive,
            enabled::get,
            () -> 1.0,
            () -> 0.15,
            () -> 10.0,
            () -> 5.0,
            () -> 360.0,
            () -> 3.0,
            () -> 180.0,
            sequenceRandom(1.0, 0.0),
            now::get);

    cmd.initialize();
    for (int i = 0; i < 100; i++) {
      now.set(now.get() + DT);
      cmd.execute();
      assertEquals(0.0, io.lastForward, 1e-9);
      assertEquals(0.0, io.lastRotation, 1e-9);
    }
    assertEquals(0, io.arcadeCalls);
    assertTrue(io.stopCalls >= 100);
  }

  @Test
  void directConstantBooleanControlsDriveTuningEnableState() {
    boolean original = DriveConstants.kShootJitterEnabled;
    try {
      DriveConstants.kShootJitterEnabled = false;
      assertFalse(DriveTuning.isShootJitterEnabled());

      DriveConstants.kShootJitterEnabled = true;
      assertTrue(DriveTuning.isShootJitterEnabled());
    } finally {
      DriveConstants.kShootJitterEnabled = original;
      DriveTuning.isShootJitterEnabled();
    }
  }

  @Test
  void holdsBasePoseDuringFirstIntervalLikeReferenceWithShake() {
    RecordingDriveIO io = new RecordingDriveIO();
    DriveSubsystem drive = new DriveSubsystem(io);
    AtomicReference<Double> now = new AtomicReference<>(0.0);

    ShootJitterCommand cmd =
        new ShootJitterCommand(
            drive,
            () -> true,
            () -> 1.0,
            () -> 0.15,
            () -> 10.0,
            () -> 5.0,
            () -> 360.0,
            () -> 3.0,
            () -> 180.0,
            sequenceRandom(1.0, 1.0),
            now::get);

    cmd.initialize();
    for (int i = 0; i < 45; i++) { // 0.90 s < 1.0 s interval
      now.set(now.get() + DT);
      cmd.execute();
      assertEquals(0.0, io.lastForward, 1e-9);
      assertEquals(0.0, io.lastRotation, 1e-9);
    }

    // Advance past 1.0 s interval -> random target sampled and chassis starts moving
    for (int i = 0; i < 10; i++) {
      now.set(now.get() + DT);
      cmd.execute();
    }
    assertTrue(io.lastForward > 0.0, "Expected forward motion after first interval elapsed");
    assertTrue(io.lastRotation > 0.0, "Expected turn motion after first interval elapsed");
  }

  @Test
  void forwardOnlyJitterMovesWithinDistanceRangeWithoutTurning() {
    RecordingDriveIO io = new RecordingDriveIO();
    DriveSubsystem drive = new DriveSubsystem(io);
    AtomicReference<Double> now = new AtomicReference<>(0.0);
    double forwardDistanceMeters = 0.15;

    ShootJitterCommand cmd =
        new ShootJitterCommand(
            drive,
            () -> true,
            () -> 0.5,
            () -> forwardDistanceMeters,
            () -> 0.0,
            () -> 5.0,
            () -> 360.0,
            () -> 3.0,
            () -> 180.0,
            sequenceRandom(1.0, 0.0), // +0.15 m then -0.15 m
            now::get);

    cmd.initialize();
    boolean sawPositive = false;
    boolean sawNegative = false;
    double estimatedPositionMeters = 0.0;
    double maxAbsPosition = 0.0;

    for (int i = 0; i < 120; i++) {
      now.set(now.get() + DT);
      cmd.execute();
      assertFalse(io.lastSquareInputs);
      assertEquals(0.0, io.lastRotation, 1e-9);
      if (io.lastForward > 1e-3) {
        sawPositive = true;
      }
      if (io.lastForward < -1e-3) {
        sawNegative = true;
      }
      estimatedPositionMeters += io.lastForward * DriveConstants.kMaxLinearSpeedMetersPerSec * DT;
      maxAbsPosition = Math.max(maxAbsPosition, Math.abs(estimatedPositionMeters));
    }

    assertTrue(sawPositive, "Expected positive forward output");
    assertTrue(sawNegative, "Expected negative backward output");
    assertTrue(
        maxAbsPosition <= forwardDistanceMeters + 0.03,
        "Expected excursion to stay within +/- forward distance, got " + maxAbsPosition);

    cmd.end(false);
    assertTrue(io.stopCalls >= 1);
  }

  @Test
  void turnOnlyJitterMovesWithinTurnRangeWithoutLinearMotion() {
    RecordingDriveIO io = new RecordingDriveIO();
    DriveSubsystem drive = new DriveSubsystem(io);
    AtomicReference<Double> now = new AtomicReference<>(0.0);
    double turnRangeDeg = 10.0;

    ShootJitterCommand cmd =
        new ShootJitterCommand(
            drive,
            () -> true,
            () -> 0.5,
            () -> 0.0,
            () -> turnRangeDeg,
            () -> 5.0,
            () -> 360.0,
            () -> 3.0,
            () -> 180.0,
            sequenceRandom(1.0, 0.0), // +10 deg then -10 deg
            now::get);

    cmd.initialize();
    boolean sawLeft = false;
    boolean sawRight = false;
    double estimatedAngleDeg = 0.0;
    double maxAbsAngleDeg = 0.0;

    for (int i = 0; i < 120; i++) {
      now.set(now.get() + DT);
      cmd.execute();
      assertFalse(io.lastSquareInputs);
      assertEquals(0.0, io.lastForward, 1e-9);
      if (io.lastRotation > 1e-3) {
        sawLeft = true;
      }
      if (io.lastRotation < -1e-3) {
        sawRight = true;
      }
      estimatedAngleDeg += io.lastRotation * DriveConstants.kMaxAngularSpeedDegPerSec * DT;
      maxAbsAngleDeg = Math.max(maxAbsAngleDeg, Math.abs(estimatedAngleDeg));
    }

    assertTrue(sawLeft, "Expected positive turn output");
    assertTrue(sawRight, "Expected negative turn output");
    assertTrue(
        maxAbsAngleDeg <= turnRangeDeg + 2.0,
        "Expected turn excursion to stay within +/- turn range, got " + maxAbsAngleDeg);
  }

  @Test
  void combinedForwardAndTurnJitterOscillatesBothAxes() {
    RecordingDriveIO io = new RecordingDriveIO();
    DriveSubsystem drive = new DriveSubsystem(io);
    AtomicReference<Double> now = new AtomicReference<>(0.0);

    ShootJitterCommand cmd =
        new ShootJitterCommand(
            drive,
            () -> true,
            () -> 0.5,
            () -> 0.15,
            () -> 10.0,
            () -> 5.0,
            () -> 360.0,
            () -> 3.0,
            () -> 180.0,
            sequenceRandom(1.0, 1.0, 0.0, 0.0),
            now::get);

    cmd.initialize();
    boolean sawForwardPos = false;
    boolean sawForwardNeg = false;
    boolean sawTurnPos = false;
    boolean sawTurnNeg = false;

    for (int i = 0; i < 120; i++) {
      now.set(now.get() + DT);
      cmd.execute();
      assertFalse(io.lastSquareInputs);
      assertTrue(Math.abs(io.lastForward) <= 1.0);
      assertTrue(Math.abs(io.lastRotation) <= 1.0);
      if (io.lastForward > 0.05) sawForwardPos = true;
      if (io.lastForward < -0.05) sawForwardNeg = true;
      if (io.lastRotation > 0.05) sawTurnPos = true;
      if (io.lastRotation < -0.05) sawTurnNeg = true;
    }

    assertTrue(sawForwardPos && sawForwardNeg, "Expected both forward and backward jitter");
    assertTrue(sawTurnPos && sawTurnNeg, "Expected both left and right turn jitter");
  }

  @Test
  void higherAccelerationProducesHigherPeakOutput() {
    double lowAccelPeak = runAndMeasurePeakForwardOutput(1.0);
    double highAccelPeak = runAndMeasurePeakForwardOutput(6.0);
    assertTrue(
        highAccelPeak > lowAccelPeak,
        "Higher acceleration should yield higher peak output: high="
            + highAccelPeak
            + ", low="
            + lowAccelPeak);
  }

  private static double runAndMeasurePeakForwardOutput(double linearAccelMps2) {
    RecordingDriveIO io = new RecordingDriveIO();
    DriveSubsystem drive = new DriveSubsystem(io);
    AtomicReference<Double> now = new AtomicReference<>(0.0);

    ShootJitterCommand cmd =
        new ShootJitterCommand(
            drive,
            () -> true,
            () -> 0.5,
            () -> 0.20,
            () -> 0.0,
            () -> linearAccelMps2,
            () -> 360.0,
            () -> 3.0,
            () -> 180.0,
            sequenceRandom(1.0),
            now::get);

    cmd.initialize();
    double peak = 0.0;
    for (int i = 0; i < 80; i++) {
      now.set(now.get() + DT);
      cmd.execute();
      peak = Math.max(peak, Math.abs(io.lastForward));
    }
    return peak;
  }
}

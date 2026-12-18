package frc.robot.subsystems.superstructure;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.*;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Superstructure extends SubsystemBase {
  private final SuperstructureIO io;
  private final SuperstructureIOInputsAutoLogged inputs = new SuperstructureIOInputsAutoLogged();
  private final Timer intakePhaseTimer = new Timer();
  private final Timer feederJamTimer = new Timer();
  private final Timer intakeJamTimer = new Timer();
  private final Timer launchReadyTimer = new Timer();
  private boolean clearingJam;
  private boolean launchReady;
  private double feederVelocitySetpointRotPerSec = 0.0;
  private double intakeLauncherVelocitySetpointRotPerSec = 0.0;

  private final SysIdRoutine feederSysId;
  private final SysIdRoutine intakeLauncherSysId;

  public Superstructure(SuperstructureIO io) {
    this.io = io;

    feederSysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(0.5).per(Second),
            Volts.of(3),
            null,
            (state) -> Logger.recordOutput("Superstructure/Feeder/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism(
            (voltage) -> setFeederVoltage(voltage.in(Volts)), null, this));

    intakeLauncherSysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(0.5).per(Second),
            Volts.of(3),
            null,
            (state) -> Logger.recordOutput(
                "Superstructure/IntakeLauncher/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism(
            (voltage) -> setIntakeLauncherVoltage(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Superstructure", inputs);
    logVelocitySetpoints();

    LoggedTunableNumber.ifChanged(
        hashCode(),
        values -> io.setFeederPID(values[0], values[1], values[2], values[3], values[4], values[5]),
        feederKs,
        feederKv,
        feederKa,
        feederKp,
        feederKi,
        feederKd);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        values -> io.setIntakeLauncherPID(
            values[0], values[1], values[2], values[3], values[4], values[5]),
        intakeLauncherKs,
        intakeLauncherKv,
        intakeLauncherKa,
        intakeLauncherKp,
        intakeLauncherKi,
        intakeLauncherKd);
  }

  private void setFeederVelocity(double velocityRotPerSec) {
    feederVelocitySetpointRotPerSec = velocityRotPerSec;
    logVelocitySetpoints();
    io.setFeederVelocity(velocityRotPerSec);
  }

  private void setIntakeLauncherVelocity(double velocityRotPerSec) {
    intakeLauncherVelocitySetpointRotPerSec = velocityRotPerSec;
    logVelocitySetpoints();
    io.setIntakeLauncherVelocity(velocityRotPerSec);
  }

  private void setFeederVoltage(double volts) {
    feederVelocitySetpointRotPerSec = 0.0;
    logVelocitySetpoints();
    io.setFeederVoltage(volts);
  }

  private void setIntakeLauncherVoltage(double volts) {
    intakeLauncherVelocitySetpointRotPerSec = 0.0;
    logVelocitySetpoints();
    io.setIntakeLauncherVoltage(volts);
  }

  public void stopAll() {
    intakePhaseTimer.stop();
    feederJamTimer.stop();
    intakeJamTimer.stop();
    launchReadyTimer.stop();
    clearingJam = false;
    launchReady = false;
    Logger.recordOutput("Superstructure/ClearingJam", false);
    Logger.recordOutput("Superstructure/LaunchReady", false);
    feederVelocitySetpointRotPerSec = 0.0;
    intakeLauncherVelocitySetpointRotPerSec = 0.0;
    logVelocitySetpoints();
    io.stop();
  }

  private void logVelocitySetpoints() {
    Logger.recordOutput(
        "Superstructure/FeederVelocitySetpointRotPerSec", feederVelocitySetpointRotPerSec);
    Logger.recordOutput(
        "Superstructure/IntakeLauncherVelocitySetpointRotPerSec",
        intakeLauncherVelocitySetpointRotPerSec);
  }

  private static boolean heldFor(Timer timer, boolean condition, double seconds) {
    if (!condition) {
      timer.stop();
      return false;
    }
    if (!timer.isRunning()) {
      timer.restart();
    }
    return timer.hasElapsed(seconds);
  }

  private static boolean stalled(double target, double velocity, double supplyAmps) {
    return Math.abs(velocity) < Math.abs(target) * jamSpeedFraction.get()
        && supplyAmps >= jamSupplyCurrentAmps.get();
  }

  public Command intake() {
    return startRun(intakePhaseTimer::restart, this::runIntake).finallyDo(this::stopAll);
  }

  private void runIntake() {
    double feederTarget = intakingFeederVelocityRotPerSec.get();
    double intakeTarget = intakingIntakeVelocityRotPerSec.get();
    double reverseSeconds = jamReverseSeconds.get();
    boolean detect = !clearingJam && reverseSeconds > 0
        && intakePhaseTimer.hasElapsed(jamStartupSeconds.get());
    boolean feederJammed = heldFor(feederJamTimer,
        detect && stalled(feederTarget, inputs.feederVelocityRotPerSec, inputs.feederCurrentAmps),
        jamConfirmSeconds.get());
    boolean intakeJammed = heldFor(intakeJamTimer,
        detect && stalled(intakeTarget, inputs.intakeLauncherVelocityRotPerSec, inputs.intakeLauncherCurrentAmps),
        jamConfirmSeconds.get());
    if (feederJammed || intakeJammed) {
      clearingJam = true;
      intakePhaseTimer.restart();
    } else if (clearingJam && intakePhaseTimer.hasElapsed(reverseSeconds)) {
      clearingJam = false;
      intakePhaseTimer.restart();
    }
    Logger.recordOutput("Superstructure/ClearingJam", clearingJam);
    setFeederVelocity(clearingJam ? -feederTarget : feederTarget);
    setIntakeLauncherVelocity(clearingJam ? -intakeTarget : intakeTarget);
  }

  /**
   * Set the rollers to the velocity setpoints for ejecting fuel out the intake.
   */
  public Command eject() {
    return runEnd(
        () -> {
          setFeederVelocity(-intakingFeederVelocityRotPerSec.get());
          setIntakeLauncherVelocity(-intakingIntakeVelocityRotPerSec.get());
        },
        this::stopAll);
  }

  // Near-hub (RB) launch
  public Command launchNearHub() {
    return runEnd(() -> runLaunch(nearHubLauncherVelocityRotPerSec.get(), true), this::stopAll);
  }

  // Far (RT) launch
  public Command launchFar() {
    return runEnd(() -> runLaunch(farLauncherVelocityRotPerSec.get(), true), this::stopAll);
  }

  /** Keep the flywheel running through spin-up and the gaps between feed pulses. */
  public Command launchPulsed(double spinupSeconds, double feedSeconds, double pauseSeconds) {
    Timer timer = new Timer();
    return startRun(
        timer::restart,
        () -> {
          double elapsed = timer.get() - spinupSeconds;
          runLaunch(
              nearHubLauncherVelocityRotPerSec.get(),
              elapsed >= 0 && elapsed % (feedSeconds + pauseSeconds) < feedSeconds);
        })
        .finallyDo(this::stopAll);
  }

  private void runLaunch(double target, boolean feedRequested) {
    double velocity = inputs.intakeLauncherVelocityRotPerSec;
    boolean spinning = inputs.intakeLauncherVelocityValid && target > 0 && velocity > 0;
    boolean atSpeed = heldFor(launchReadyTimer,
        spinning && velocity >= target - launchReadyMarginRotPerSec.get(),
        launchReadySeconds.get());
    launchReady = atSpeed
        || (launchReady && spinning && velocity >= target - launchDropMarginRotPerSec.get());
    Logger.recordOutput("Superstructure/LaunchReady", launchReady);
    setIntakeLauncherVelocity(target);
    setFeederVelocity(launchReady && feedRequested ? launchingFeederVelocityRotPerSec.get() : 0.0);
  }

  // SysId
  public Command sysIdFeederQuasistatic(SysIdRoutine.Direction direction) {
    return feederSysId
        .quasistatic(direction)
        .beforeStarting(() -> setIntakeLauncherVoltage(0.0))
        .andThen(() -> setFeederVoltage(0.0));
  }

  public Command sysIdFeederDynamic(SysIdRoutine.Direction direction) {
    return feederSysId
        .dynamic(direction)
        .beforeStarting(() -> setIntakeLauncherVoltage(0.0))
        .andThen(() -> setFeederVoltage(0.0));
  }

  public Command sysIdIntakeLauncherQuasistatic(SysIdRoutine.Direction direction) {
    return intakeLauncherSysId
        .quasistatic(direction)
        .beforeStarting(() -> setFeederVoltage(0.0))
        .andThen(() -> setIntakeLauncherVoltage(0.0));
  }

  public Command sysIdIntakeLauncherDynamic(SysIdRoutine.Direction direction) {
    return intakeLauncherSysId
        .dynamic(direction)
        .beforeStarting(() -> setFeederVoltage(0.0))
        .andThen(() -> setIntakeLauncherVoltage(0.0));
  }

  public Command setFeederVelocityLow() {
    return Commands.runEnd(() -> setFeederVelocity(2), this::stopAll, this);
  }

  public Command setFeederVelocityHigh() {
    return Commands.runEnd(() -> setFeederVelocity(25), this::stopAll, this);
  }

  public Command setIntakeLauncherVelocityLow() {
    return Commands.runEnd(() -> setIntakeLauncherVelocity(2), this::stopAll, this);
  }

  public Command setIntakeLauncherVelocityHigh() {
    return Commands.runEnd(() -> setIntakeLauncherVelocity(25), this::stopAll, this);
  }
}

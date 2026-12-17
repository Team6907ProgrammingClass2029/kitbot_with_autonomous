package frc.robot.subsystems.superstructure;

import static frc.robot.subsystems.superstructure.SuperstructureConstants.feederKa;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.feederKd;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.feederKi;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.feederKp;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.feederKs;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.feederKv;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakeLauncherKa;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakeLauncherKd;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakeLauncherKi;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakeLauncherKp;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakeLauncherKs;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakeLauncherKv;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakingFeederVelocityRotPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakingIntakeVelocityRotPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.launchingFeederVelocityRotPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.launchingLauncherVelocityRotPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.spinUpFeederVelocityRotPerSec;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.spinUpSeconds;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Superstructure extends SubsystemBase {
  private final SuperstructureIO io;
  private final SuperstructureIOInputsAutoLogged inputs = new SuperstructureIOInputsAutoLogged();
  private final Timer spinUpTimer = new Timer();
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

  private void stopAll() {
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

  /** Set the rollers to the velocity setpoints for intaking. */
  public Command intake() {
    return runEnd(
        () -> {
          setFeederVelocity(intakingFeederVelocityRotPerSec.get());
          setIntakeLauncherVelocity(intakingIntakeVelocityRotPerSec.get());
        },
        this::stopAll);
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

  /**
   * Set the rollers to the velocity setpoints for launching. Spins up before
   * feeding fuel.
   */
  public Command launch() {
    return Commands.sequence(
        runOnce(spinUpTimer::restart),
        run(
            () -> {
              setFeederVelocity(spinUpFeederVelocityRotPerSec.get());
              setIntakeLauncherVelocity(launchingLauncherVelocityRotPerSec.get());
            })
            .until(() -> spinUpTimer.hasElapsed(spinUpSeconds.get())),
        run(
            () -> {
              setFeederVelocity(launchingFeederVelocityRotPerSec.get());
              setIntakeLauncherVelocity(launchingLauncherVelocityRotPerSec.get());
            }))
        .finallyDo(this::stopAll);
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

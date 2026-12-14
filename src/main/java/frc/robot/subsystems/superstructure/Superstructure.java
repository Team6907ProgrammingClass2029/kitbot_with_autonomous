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
            (voltage) -> io.setFeederVoltage(voltage.in(Volts)), null, this));

    intakeLauncherSysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(0.5).per(Second),
            Volts.of(3),
            null,
            (state) -> Logger.recordOutput(
                "Superstructure/IntakeLauncher/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism(
            (voltage) -> io.setIntakeLauncherVoltage(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Superstructure", inputs);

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

  private void setFeederVelocityOrStop(double velocityRotPerSec) {
    io.setFeederVelocity(velocityRotPerSec);
  }

  /** Set the rollers to the velocity setpoints for intaking. */
  public Command intake() {
    return runEnd(
        () -> {
          io.setFeederVelocity(intakingFeederVelocityRotPerSec.get());
          io.setIntakeLauncherVelocity(intakingIntakeVelocityRotPerSec.get());
        },
        io::stop);
  }

  /**
   * Set the rollers to the velocity setpoints for ejecting fuel out the intake.
   */
  public Command eject() {
    return runEnd(
        () -> {
          io.setFeederVelocity(-intakingFeederVelocityRotPerSec.get());
          io.setIntakeLauncherVelocity(-intakingIntakeVelocityRotPerSec.get());
        },
        io::stop);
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
              setFeederVelocityOrStop(spinUpFeederVelocityRotPerSec.get());
              io.setIntakeLauncherVelocity(launchingLauncherVelocityRotPerSec.get());
            })
            .until(() -> spinUpTimer.hasElapsed(spinUpSeconds.get())),
        run(
            () -> {
              io.setFeederVelocity(launchingFeederVelocityRotPerSec.get());
              io.setIntakeLauncherVelocity(launchingLauncherVelocityRotPerSec.get());
            }))
        .finallyDo(io::stop);
  }

  // SysId
  public Command sysIdFeederQuasistatic(SysIdRoutine.Direction direction) {
    return feederSysId
        .quasistatic(direction)
        .beforeStarting(() -> io.setIntakeLauncherVoltage(0.0))
        .andThen(() -> io.setFeederVoltage(0.0));
  }

  public Command sysIdFeederDynamic(SysIdRoutine.Direction direction) {
    return feederSysId
        .dynamic(direction)
        .beforeStarting(() -> io.setIntakeLauncherVoltage(0.0))
        .andThen(() -> io.setFeederVoltage(0.0));
  }

  public Command sysIdIntakeLauncherQuasistatic(SysIdRoutine.Direction direction) {
    return intakeLauncherSysId
        .quasistatic(direction)
        .beforeStarting(() -> io.setFeederVoltage(0.0))
        .andThen(() -> io.setIntakeLauncherVoltage(0.0));
  }

  public Command sysIdIntakeLauncherDynamic(SysIdRoutine.Direction direction) {
    return intakeLauncherSysId
        .dynamic(direction)
        .beforeStarting(() -> io.setFeederVoltage(0.0))
        .andThen(() -> io.setIntakeLauncherVoltage(0.0));
  }

  public Command setFeederVelocityLow() {
    return Commands.runEnd(() -> io.setFeederVelocity(2), 
    () -> io.stop() ,this);
  }

  public Command setFeederVelocityHigh() {
    return Commands.runEnd(() -> io.setFeederVelocity(25), io::stop,this);
  }

  public Command setIntakeLauncherVelocityLow() {
    return Commands.runEnd(() -> io.setIntakeLauncherVelocity(2),io::stop,this);
  }

  public Command setIntakeLauncherVelocityHigh() {
    return Commands.runEnd(() -> io.setIntakeLauncherVelocity(25),io::stop, this);
  }
}

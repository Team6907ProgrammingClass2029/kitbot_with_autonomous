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
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakingFeederVelocityRadPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.intakingIntakeVelocityRadPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.launchingFeederVelocityRadPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.launchingLauncherVelocityRadPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.spinUpFeederVelocityRadPerSec;
import static frc.robot.subsystems.superstructure.SuperstructureConstants.spinUpSeconds;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.Logger;

public class Superstructure extends SubsystemBase {
  private final SuperstructureIO io;
  private final SuperstructureIOInputsAutoLogged inputs = new SuperstructureIOInputsAutoLogged();
  private final Timer spinUpTimer = new Timer();

  public Superstructure(SuperstructureIO io) {
    this.io = io;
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
        values ->
            io.setIntakeLauncherPID(
                values[0], values[1], values[2], values[3], values[4], values[5]),
        intakeLauncherKs,
        intakeLauncherKv,
        intakeLauncherKa,
        intakeLauncherKp,
        intakeLauncherKi,
        intakeLauncherKd);
  }

  private void setFeederVelocityOrStop(double velocityRadPerSec) {
    if (velocityRadPerSec == 0.0) {
      io.setFeederVoltage(0.0);
    } else {
      io.setFeederVelocity(velocityRadPerSec);
    }
  }

  /** Set the rollers to the velocity setpoints for intaking. */
  public Command intake() {
    return runEnd(
        () -> {
          io.setFeederVelocity(intakingFeederVelocityRadPerSec.get());
          io.setIntakeLauncherVelocity(intakingIntakeVelocityRadPerSec.get());
        },
        io::stop);
  }

  /** Set the rollers to the velocity setpoints for ejecting fuel out the intake. */
  public Command eject() {
    return runEnd(
        () -> {
          io.setFeederVelocity(-intakingFeederVelocityRadPerSec.get());
          io.setIntakeLauncherVelocity(-intakingIntakeVelocityRadPerSec.get());
        },
        io::stop);
  }

  /**
   * Set the rollers to the velocity setpoints for launching. Spins up before feeding fuel.
   */
  public Command launch() {
    return Commands.sequence(
            runOnce(spinUpTimer::restart),
            run(
                    () -> {
                      setFeederVelocityOrStop(spinUpFeederVelocityRadPerSec.get());
                      io.setIntakeLauncherVelocity(launchingLauncherVelocityRadPerSec.get());
                    })
                .until(() -> spinUpTimer.hasElapsed(spinUpSeconds.get())),
            run(
                () -> {
                  io.setFeederVelocity(launchingFeederVelocityRadPerSec.get());
                  io.setIntakeLauncherVelocity(launchingLauncherVelocityRadPerSec.get());
                }))
        .finallyDo(io::stop);
  }
}

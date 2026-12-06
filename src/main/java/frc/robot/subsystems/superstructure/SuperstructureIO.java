package frc.robot.subsystems.superstructure;

import org.littletonrobotics.junction.AutoLog;

public interface SuperstructureIO {
    @AutoLog
    public static class SuperstructureIOInputs {
        public double feederPositionRad = 0.0;
        public double feederVelocityRadPerSec = 0.0;
        public double feederAppliedVolts = 0.0;
        public double feederCurrentAmps = 0.0;

        public double intakeLauncherPositionRad = 0.0;
        public double intakeLauncherVelocityRadPerSec = 0.0;
        public double intakeLauncherAppliedVolts = 0.0;
        public double intakeLauncherCurrentAmps = 0.0;
    }

    /** Update the set of loggable inputs. */
    public default void updateInputs(SuperstructureIOInputs inputs) {
    }

    /** Run the feeder at the specified voltage. */
    public default void setFeederVoltage(double volts) {
    }

    /** Run the intake and launcher at the specified voltage. */
    public default void setIntakeLauncherVoltage(double volts) {
    }

    /** Run the feeder at the specified angular velocity (rad/s). */
    public default void setFeederVelocity(double velocityRadPerSec) {
    }

    /** Run the intake and launcher at the specified angular velocity (rad/s). */
    public default void setIntakeLauncherVelocity(double velocityRadPerSec) {
    }

    /** Configure the feeder Slot 0 PID/FF gains. */
    public default void setFeederPID(
            double kS, double kV, double kA, double kP, double kI, double kD) {
    }

    /** Configure the intake and launcher Slot 0 PID/FF gains. */
    public default void setIntakeLauncherPID(
            double kS, double kV, double kA, double kP, double kI, double kD) {
    }

    /** Stop both feeder and intake/launcher motors. */
    public default void stop() {
        setFeederVoltage(0.0);
        setIntakeLauncherVoltage(0.0);
    }
}

package frc.robot.subsystems.superstructure;

import frc.robot.util.LoggedTunableNumber;

public class SuperstructureConstants {
    public static final int feederCanId = 0; // TODO: Update to correct CAN ID
    public static final double feederMotorReduction = 1.0;
    public static final int feederCurrentLimit = 60;

    public static final int intakeLauncherCanId = 0; // TODO: Update to correct CAN ID
    public static final double intakeLauncherMotorReduction = 1.0;
    public static final int intakeLauncherCurrentLimit = 60;

    // Velocity setpoints (rad/s)
    public static final LoggedTunableNumber intakingFeederVelocityRadPerSec =
            new LoggedTunableNumber("Superstructure/IntakingFeederVelocityRadPerSec", 0.0); // TODO: Tune
    public static final LoggedTunableNumber intakingIntakeVelocityRadPerSec =
            new LoggedTunableNumber("Superstructure/IntakingIntakeVelocityRadPerSec", 0.0); // TODO: Tune
    public static final LoggedTunableNumber launchingFeederVelocityRadPerSec =
            new LoggedTunableNumber("Superstructure/LaunchingFeederVelocityRadPerSec", 0.0); // TODO: Tune
    public static final LoggedTunableNumber launchingLauncherVelocityRadPerSec =
            new LoggedTunableNumber("Superstructure/LaunchingLauncherVelocityRadPerSec", 0.0); // TODO: Tune
    public static final LoggedTunableNumber spinUpFeederVelocityRadPerSec =
            new LoggedTunableNumber("Superstructure/SpinUpFeederVelocityRadPerSec", 0.0); // TODO: Tune
    public static final LoggedTunableNumber spinUpSeconds =
            new LoggedTunableNumber("Superstructure/SpinUpSeconds", 0.0); // TODO: Tune

    // Feeder VelocityVoltage Slot 0 gains (mechanism rotations)
    public static final LoggedTunableNumber feederKs =
            new LoggedTunableNumber("Superstructure/Feeder/kS", 0.0); // TODO: Tune
    public static final LoggedTunableNumber feederKv =
            new LoggedTunableNumber("Superstructure/Feeder/kV", 0.0); // TODO: Tune
    public static final LoggedTunableNumber feederKa =
            new LoggedTunableNumber("Superstructure/Feeder/kA", 0.0); // TODO: Tune
    public static final LoggedTunableNumber feederKp =
            new LoggedTunableNumber("Superstructure/Feeder/kP", 0.0); // TODO: Tune
    public static final LoggedTunableNumber feederKi =
            new LoggedTunableNumber("Superstructure/Feeder/kI", 0.0); // TODO: Tune
    public static final LoggedTunableNumber feederKd =
            new LoggedTunableNumber("Superstructure/Feeder/kD", 0.0); // TODO: Tune

    // Intake/Launcher VelocityVoltage Slot 0 gains (mechanism rotations)
    public static final LoggedTunableNumber intakeLauncherKs =
            new LoggedTunableNumber("Superstructure/IntakeLauncher/kS", 0.0); // TODO: Tune
    public static final LoggedTunableNumber intakeLauncherKv =
            new LoggedTunableNumber("Superstructure/IntakeLauncher/kV", 0.0); // TODO: Tune
    public static final LoggedTunableNumber intakeLauncherKa =
            new LoggedTunableNumber("Superstructure/IntakeLauncher/kA", 0.0); // TODO: Tune
    public static final LoggedTunableNumber intakeLauncherKp =
            new LoggedTunableNumber("Superstructure/IntakeLauncher/kP", 0.0); // TODO: Tune
    public static final LoggedTunableNumber intakeLauncherKi =
            new LoggedTunableNumber("Superstructure/IntakeLauncher/kI", 0.0); // TODO: Tune
    public static final LoggedTunableNumber intakeLauncherKd =
            new LoggedTunableNumber("Superstructure/IntakeLauncher/kD", 0.0); // TODO: Tune
}

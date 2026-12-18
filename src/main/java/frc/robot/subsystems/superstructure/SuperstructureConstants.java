package frc.robot.subsystems.superstructure;

import frc.robot.util.LoggedTunableNumber;

public class SuperstructureConstants {
        public static final int feederCanId = 5;
        public static final double feederMotorReduction = 1.0;
        public static final int feederCurrentLimit = 60;

        public static final int intakeLauncherCanId = 6;
        public static final double intakeLauncherMotorReduction = 1.0;
        public static final int intakeLauncherCurrentLimit = 60;

        // Velocity setpoints (mechanism rot/s)
        public static final LoggedTunableNumber intakingFeederVelocityRotPerSec = new LoggedTunableNumber(
                        "Superstructure/IntakingFeederVelocityRotPerSec", -52.0);
        public static final LoggedTunableNumber intakingIntakeVelocityRotPerSec = new LoggedTunableNumber(
                        "Superstructure/IntakingIntakeVelocityRotPerSec", 12.5);
        public static final LoggedTunableNumber launchingFeederVelocityRotPerSec = new LoggedTunableNumber(
                        "Superstructure/LaunchingFeederVelocityRotPerSec", 42.0);

        public static final LoggedTunableNumber nearHubLauncherVelocityRotPerSec = new LoggedTunableNumber(
                        "Superstructure/NearHubLauncherVelocityRotPerSec", 65.0);
        public static final LoggedTunableNumber farLauncherVelocityRotPerSec = new LoggedTunableNumber(
                        "Superstructure/FarLauncherVelocityRotPerSec", 80.0);

        public static final LoggedTunableNumber jamStartupSeconds = new LoggedTunableNumber(
                        "Superstructure/Jam/StartupSeconds", 0.25);
        public static final LoggedTunableNumber jamSpeedFraction = new LoggedTunableNumber(
                        "Superstructure/Jam/SpeedFraction", 0.5);
        public static final LoggedTunableNumber jamSupplyCurrentAmps = new LoggedTunableNumber(
                        "Superstructure/Jam/SupplyCurrentAmps", 20.0);
        public static final LoggedTunableNumber jamConfirmSeconds = new LoggedTunableNumber(
                        "Superstructure/Jam/ConfirmSeconds", 0.15);
        public static final LoggedTunableNumber jamReverseSeconds = new LoggedTunableNumber(
                        "Superstructure/Jam/ReverseSeconds", 0.12);

        public static final LoggedTunableNumber launchReadyMarginRotPerSec = new LoggedTunableNumber(
                        "Superstructure/Launch/ReadyMarginRotPerSec", 3.0);
        public static final LoggedTunableNumber launchDropMarginRotPerSec = new LoggedTunableNumber(
                        "Superstructure/Launch/DropMarginRotPerSec", 10.0);
        public static final LoggedTunableNumber launchReadySeconds = new LoggedTunableNumber(
                        "Superstructure/Launch/ReadySeconds", 0.06);

        // Feeder VelocityVoltage Slot 0 gains (mechanism rotations)
        public static final LoggedTunableNumber feederKs = new LoggedTunableNumber("Superstructure/Feeder/kS", 0.08);
        public static final LoggedTunableNumber feederKv = new LoggedTunableNumber("Superstructure/Feeder/kV", 0.107);
        public static final LoggedTunableNumber feederKa = new LoggedTunableNumber("Superstructure/Feeder/kA", 0.0);
        public static final LoggedTunableNumber feederKp = new LoggedTunableNumber("Superstructure/Feeder/kP", 0.1);
        public static final LoggedTunableNumber feederKi = new LoggedTunableNumber("Superstructure/Feeder/kI", 0.01);
        public static final LoggedTunableNumber feederKd = new LoggedTunableNumber("Superstructure/Feeder/kD", 0.005);

        // Intake/Launcher VelocityVoltage Slot 0 gains (mechanism rotations)
        public static final LoggedTunableNumber intakeLauncherKs = new LoggedTunableNumber(
                        "Superstructure/IntakeLauncher/kS", 0.177);
        public static final LoggedTunableNumber intakeLauncherKv = new LoggedTunableNumber(
                        "Superstructure/IntakeLauncher/kV", 0.1162);
        public static final LoggedTunableNumber intakeLauncherKa = new LoggedTunableNumber(
                        "Superstructure/IntakeLauncher/kA", 0.0);
        public static final LoggedTunableNumber intakeLauncherKp = new LoggedTunableNumber(
                        "Superstructure/IntakeLauncher/kP", 0.2);
        public static final LoggedTunableNumber intakeLauncherKi = new LoggedTunableNumber(
                        "Superstructure/IntakeLauncher/kI", 0.1);
        public static final LoggedTunableNumber intakeLauncherKd = new LoggedTunableNumber(
                        "Superstructure/IntakeLauncher/kD", 0.003);
}

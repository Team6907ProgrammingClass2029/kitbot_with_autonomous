package frc.robot;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.DriveIOReal;
import frc.robot.subsystems.drive.DriveTuning;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.SuperstructureIOTalonFX;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final DriveSubsystem drive;
  private final Superstructure superstructure;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(OperatorConstants.kDriverControllerPort);

  // Dashboard input for selecting the autonomous routine
  private final LoggedDashboardChooser<String> autoChooser;

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {

    // Initialize the superstructure subsystem based on the real hardware or
    // simulation
    superstructure = new Superstructure(new SuperstructureIOTalonFX());
    drive = new DriveSubsystem(new DriveIOReal());

    // Set up the autonomous routine chooser, including SysId routines
    autoChooser = new LoggedDashboardChooser<>("Auto Routine");
    autoChooser.addDefaultOption("Nothing", "Nothing");
    autoChooser.addOption(
        "Feeder SysId (Quasistatic Forward)", "Feeder SysId (Quasistatic Forward)");
    autoChooser.addOption(
        "Feeder SysId (Quasistatic Reverse)", "Feeder SysId (Quasistatic Reverse)");
    autoChooser.addOption("Feeder SysId (Dynamic Forward)", "Feeder SysId (Dynamic Forward)");
    autoChooser.addOption("Feeder SysId (Dynamic Reverse)", "Feeder SysId (Dynamic Reverse)");
    autoChooser.addOption(
        "Intake Launcher SysId (Quasistatic Forward)",
        "Intake Launcher SysId (Quasistatic Forward)");
    autoChooser.addOption(
        "Intake Launcher SysId (Quasistatic Reverse)",
        "Intake Launcher SysId (Quasistatic Reverse)");
    autoChooser.addOption(
        "Intake Launcher SysId (Dynamic Forward)", "Intake Launcher SysId (Dynamic Forward)");
    autoChooser.addOption(
        "Intake Launcher SysId (Dynamic Reverse)", "Intake Launcher SysId (Dynamic Reverse)");

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be
   * created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing
   * it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */

  private void configureButtonBindings() {
    // Default drive command, normal arcade drive
    drive.setDefaultCommand(
        drive.arcadeDriveCommand(() -> -controller.getLeftY(), () -> -controller.getRightX()));

    // Control bindings for superstructure
    controller.leftBumper().whileTrue(superstructure.intake());
    controller.rightBumper().whileTrue(superstructure.launch());
    controller
        .rightBumper()
        .and(DriveTuning::isShootJitterEnabled)
        .whileTrue(DriveCommands.shootJitter(drive));
    controller.a().whileTrue(superstructure.eject());

    // tuning
    controller.x().whileTrue(superstructure.setFeederVelocityLow());
    controller.y().whileTrue(superstructure.setFeederVelocityHigh());
    controller.b().whileTrue(superstructure.setIntakeLauncherVelocityLow());
    controller.povDown().whileTrue(superstructure.setIntakeLauncherVelocityHigh());
  }

  public Command getAutonomousCommand() {
    String auto = autoChooser.get();

    if ("Feeder SysId (Quasistatic Forward)".equals(auto)) {
      return superstructure.sysIdFeederQuasistatic(SysIdRoutine.Direction.kForward);
    }
    if ("Feeder SysId (Quasistatic Reverse)".equals(auto)) {
      return superstructure.sysIdFeederQuasistatic(SysIdRoutine.Direction.kReverse);
    }
    if ("Feeder SysId (Dynamic Forward)".equals(auto)) {
      return superstructure.sysIdFeederDynamic(SysIdRoutine.Direction.kForward);
    }
    if ("Feeder SysId (Dynamic Reverse)".equals(auto)) {
      return superstructure.sysIdFeederDynamic(SysIdRoutine.Direction.kReverse);
    }
    if ("Intake Launcher SysId (Quasistatic Forward)".equals(auto)) {
      return superstructure.sysIdIntakeLauncherQuasistatic(SysIdRoutine.Direction.kForward);
    }
    if ("Intake Launcher SysId (Quasistatic Reverse)".equals(auto)) {
      return superstructure.sysIdIntakeLauncherQuasistatic(SysIdRoutine.Direction.kReverse);
    }
    if ("Intake Launcher SysId (Dynamic Forward)".equals(auto)) {
      return superstructure.sysIdIntakeLauncherDynamic(SysIdRoutine.Direction.kForward);
    }
    if ("Intake Launcher SysId (Dynamic Reverse)".equals(auto)) {
      return superstructure.sysIdIntakeLauncherDynamic(SysIdRoutine.Direction.kReverse);
    }

    return Autos.auto(drive);
  }

}

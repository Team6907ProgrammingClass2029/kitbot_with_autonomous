package frc.robot;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.drive.DriveIOReal;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.DriveTuning;
import frc.robot.subsystems.superstructure.Superstructure;
import frc.robot.subsystems.superstructure.SuperstructureIOTalonFX;
import java.util.function.DoubleSupplier;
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
  private final LoggedDashboardChooser<Command> autoChooser;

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
    Command planA = Autos.centerPreload(drive, superstructure);
    autoChooser.addDefaultOption(planA.getName(), planA);
    for (Autos.StartSide side : Autos.StartSide.values()) {
      Command planB = Autos.nearHubIntake(drive, superstructure, side);
      autoChooser.addOption(planB.getName(), planB);
    }
    autoChooser.addOption("Nothing", Commands.none());
    autoChooser.addOption(
        "Feeder SysId (Quasistatic Forward)",
        superstructure.sysIdFeederQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Feeder SysId (Quasistatic Reverse)",
        superstructure.sysIdFeederQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Feeder SysId (Dynamic Forward)",
        superstructure.sysIdFeederDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Feeder SysId (Dynamic Reverse)",
        superstructure.sysIdFeederDynamic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Intake Launcher SysId (Quasistatic Forward)",
        superstructure.sysIdIntakeLauncherQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Intake Launcher SysId (Quasistatic Reverse)",
        superstructure.sysIdIntakeLauncherQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Intake Launcher SysId (Dynamic Forward)",
        superstructure.sysIdIntakeLauncherDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Intake Launcher SysId (Dynamic Reverse)",
        superstructure.sysIdIntakeLauncherDynamic(SysIdRoutine.Direction.kReverse));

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
    configureDriveBindings(drive, controller);
    var manual = RobotModeTriggers.teleop().or(RobotModeTriggers.test());

    // Control bindings for superstructure
    manual.and(controller.leftBumper()).whileTrue(superstructure.intake());
    manual.and(controller.rightBumper()).whileTrue(superstructure.launchNearHub());
    manual.and(controller.rightTrigger()).whileTrue(superstructure.launchFar());
    manual.and(controller.a()).whileTrue(superstructure.eject());

    // tuning
    manual.and(controller.x()).whileTrue(superstructure.setFeederVelocityLow());
    manual.and(controller.y()).whileTrue(superstructure.setFeederVelocityHigh());
    manual.and(controller.b()).whileTrue(superstructure.setIntakeLauncherVelocityLow());
    manual.and(controller.povDown()).whileTrue(superstructure.setIntakeLauncherVelocityHigh());
  }

  static void configureDriveBindings(DriveSubsystem drive, CommandXboxController controller) {
    var manual = RobotModeTriggers.teleop().or(RobotModeTriggers.test());
    DoubleSupplier forward = () -> manual.getAsBoolean() ? controller.getLeftY() : 0.0;
    DoubleSupplier turn = () -> manual.getAsBoolean() ? -controller.getRightX() : 0.0;
    drive.setDefaultCommand(
        DriveCommands.arcadeDrive(
            drive, forward, turn,
            () -> manual.getAsBoolean()
                && controller.getLeftTriggerAxis() >= DriveConstants.kSlowTriggerThreshold));

    manual.and(controller.rightBumper().or(controller.rightTrigger()))
        .and(DriveTuning::isShootJitterEnabled)
        .and(() -> DriveCommands.sticksCentered(forward.getAsDouble(), turn.getAsDouble()))
        .whileTrue(DriveCommands.shootJitter(drive));
  }

  public Command getAutonomousCommand() {
    return autoChooser.get();
  }

}

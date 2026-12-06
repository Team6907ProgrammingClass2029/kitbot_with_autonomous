package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.subsystems.DriveIOReal;
import frc.robot.subsystems.DriveSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class RobotContainer {
  private final DriveSubsystem m_drive = new DriveSubsystem(new DriveIOReal());

  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  public RobotContainer() {
    configureButtonBindings();
  }

  /** 底盘默认命令：没有别的命令占用底盘时一直读手柄。 */
  private void configureButtonBindings() {
    m_drive.setDefaultCommand(
        m_drive.arcadeDriveCommand(
            () -> -m_driverController.getLeftY(),
            () -> -m_driverController.getRightX()));
  }

  public Command getAutonomousCommand() {
    return Autos.auto(m_drive);
  }
}
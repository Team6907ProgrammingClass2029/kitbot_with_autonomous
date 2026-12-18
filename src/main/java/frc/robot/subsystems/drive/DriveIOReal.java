package frc.robot.subsystems.drive;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;

public class DriveIOReal implements DriveIO {

  private final WPI_TalonSRX m_leftMaster = new WPI_TalonSRX(DriveConstants.kLeftMasterCanId);
  private final WPI_TalonSRX m_rightMaster = new WPI_TalonSRX(DriveConstants.kRightMasterCanId);
  private final WPI_VictorSPX m_leftFollower = new WPI_VictorSPX(DriveConstants.kLeftFollowerCanId);
  private final WPI_VictorSPX m_rightFollower = new WPI_VictorSPX(DriveConstants.kRightFollowerCanId);

  private final DifferentialDrive m_drive = new DifferentialDrive(m_leftMaster, m_rightMaster);

  public DriveIOReal() {
    m_rightMaster.setInverted(true);
    m_rightFollower.setInverted(true);

    m_leftMaster.setNeutralMode(NeutralMode.Brake);
    m_rightMaster.setNeutralMode(NeutralMode.Brake);
    m_leftFollower.setNeutralMode(NeutralMode.Brake);
    m_rightFollower.setNeutralMode(NeutralMode.Brake);

    m_leftFollower.follow(m_leftMaster);
    m_rightFollower.follow(m_rightMaster);
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    inputs.leftVolts = m_leftMaster.getMotorOutputVoltage();
    inputs.rightVolts = m_rightMaster.getMotorOutputVoltage();
  }

  @Override
  public void setInputDeadbandEnabled(boolean enabled) {
    m_drive.setDeadband(enabled ? DifferentialDrive.kDefaultDeadband : 0.0);
  }

  @Override
  public void arcadeDrive(double forward, double rotation) {
    m_drive.arcadeDrive(forward, rotation);
  }

  @Override
  public void arcadeDrive(double forward, double rotation, boolean squareInputs) {
    m_drive.arcadeDrive(forward, rotation, squareInputs);
  }

  @Override
  public void tankDriveVolts(double leftVolts, double rightVolts) {
    m_leftMaster.setVoltage(leftVolts);
    m_rightMaster.setVoltage(rightVolts);
    m_drive.feed();
  }

  @Override
  public void stop() {
    m_drive.arcadeDrive(0, 0);
  }
}

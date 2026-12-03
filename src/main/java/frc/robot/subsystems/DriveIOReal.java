package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.ControlMode;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;

public class DriveIOReal implements DriveIO {

  private static final int kLeftMasterCanId = 1;
  private static final int kRightMasterCanId = 3;
  private static final int kLeftFollowerCanId = 2;
  private static final int kRightFollowerCanId = 4; //TODO

  private final WPI_TalonSRX m_leftMaster = new WPI_TalonSRX(kLeftMasterCanId);
  private final WPI_TalonSRX m_rightMaster = new WPI_TalonSRX(kRightMasterCanId);
  private final WPI_VictorSPX m_leftFollower = new WPI_VictorSPX(kLeftFollowerCanId);
  private final WPI_VictorSPX m_rightFollower = new WPI_VictorSPX(kRightFollowerCanId);

  private final DifferentialDrive m_drive = new DifferentialDrive(m_leftMaster, m_rightMaster);

  public DriveIOReal() {
    m_rightMaster.setInverted(true);
    m_rightFollower.setInverted(true);

    m_leftMaster.setNeutralMode(NeutralMode.Brake);
    m_rightMaster.setNeutralMode(NeutralMode.Brake);

    m_leftFollower.follow(m_leftMaster);
    m_rightFollower.follow(m_rightMaster);
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    inputs.leftVolts = m_leftMaster.getMotorOutputVoltage();
    inputs.rightVolts = m_rightMaster.getMotorOutputVoltage();
  }

  @Override
  public void arcadeDrive(double forward, double rotation) {
    m_drive.arcadeDrive(forward, rotation);
  }

  @Override
  public void stop() {
    m_drive.arcadeDrive(0, 0);
  }
}
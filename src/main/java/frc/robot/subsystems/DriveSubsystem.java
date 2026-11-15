
package frc.robot.subsystems;

import com.ctre.phoenix.motorcontrol.ControlMode;
import com.ctre.phoenix.motorcontrol.can.WPI_TalonSRX;
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class DriveSubsystem extends SubsystemBase {

  private static final int kLeftMasterCanId   = 1;
  private static final int kRightMasterCanId  = 3;
  private static final int kLeftFollowerCanId = 2;
  private static final int kRightFollowerCanId = 4; //TODO

  private static final WPI_TalonSRX m_leftMaster = new WPI_TalonSRX(kLeftMasterCanId);
  private static final WPI_TalonSRX m_rightMaster = new WPI_TalonSRX(kRightMasterCanId);
  private static final WPI_VictorSPX m_leftFollower = new WPI_VictorSPX(kLeftFollowerCanId);
  private static final WPI_VictorSPX m_rightFollower = new WPI_VictorSPX(kRightFollowerCanId);

  private final DifferentialDrive m_drive = new DifferentialDrive(m_leftMaster, m_rightMaster);

  public DriveSubsystem() {
    m_rightMaster.setInverted(true);
    m_rightFollower.setInverted(true);

    m_leftMaster.setNeutralMode(NeutralMode.Brake);
    m_rightMaster.setNeutralMode(NeutralMode.Brake);

    m_leftFollower.follow(m_leftMaster);
    m_rightFollower.follow(m_rightMaster);
  }

  public Command exampleMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          /* one-time action goes here */
        });
  }

  public void arcadeDrive(double forward, double rotation) {
    m_drive.arcadeDrive(forward, rotation);
  }

  public void stop() {
    m_drive.arcadeDrive(0, 0);
  }
  
  public Command turnOpenLoop(double rotation, double seconds) {
    return runEnd(
            () -> arcadeDrive(0.0, rotation),
            this::stop)
        .withTimeout(seconds);
  }

  public Command driveForwardOpenLoop(double speed, double seconds) {
    return runEnd(
            () -> arcadeDrive(speed, 0.0),
            this::stop)
        .withTimeout(seconds);
  }

  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}

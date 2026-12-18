package frc.robot.subsystems.superstructure;

import static frc.robot.subsystems.superstructure.SuperstructureConstants.*;
import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/**
 * This superstructure implementation is for Talon FXs driving motors like the
 * Falon 500, Kraken
 * X44, or Kraken X60.
 */
public class SuperstructureIOTalonFX implements SuperstructureIO {
    private final TalonFX feeder = new TalonFX(feederCanId);
    private final StatusSignal<Angle> feederPositionRot = feeder.getPosition();
    private final StatusSignal<AngularVelocity> feederVelocityRotPerSec = feeder.getVelocity();
    private final StatusSignal<Voltage> feederAppliedVolts = feeder.getMotorVoltage();
    private final StatusSignal<Current> feederCurrentAmps = feeder.getSupplyCurrent();

    private final TalonFX intakeLauncher = new TalonFX(intakeLauncherCanId);
    private final StatusSignal<Angle> intakeLauncherPositionRot = intakeLauncher.getPosition();
    private final StatusSignal<AngularVelocity> intakeLauncherVelocityRotPerSec = intakeLauncher.getVelocity();
    private final StatusSignal<Voltage> intakeLauncherAppliedVolts = intakeLauncher.getMotorVoltage();
    private final StatusSignal<Current> intakeLauncherCurrentAmps = intakeLauncher.getSupplyCurrent();

    private final VoltageOut feederVoltageRequest = new VoltageOut(0.0);
    private final VoltageOut intakeLauncherVoltageRequest = new VoltageOut(0.0);
    private final VelocityVoltage feederVelocityRequest = new VelocityVoltage(0.0);
    private final VelocityVoltage intakeLauncherVelocityRequest = new VelocityVoltage(0.0);
    private final CoastOut coastRequest = new CoastOut();

    public SuperstructureIOTalonFX() {
        var feederConfig = new TalonFXConfiguration();
        feederConfig.CurrentLimits.SupplyCurrentLimit = feederCurrentLimit;
        feederConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        feederConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        feederConfig.Feedback.SensorToMechanismRatio = feederMotorReduction;
        feederConfig.Slot0 = createSlot0Configs(
                feederKs.get(),
                feederKv.get(),
                feederKa.get(),
                feederKp.get(),
                feederKi.get(),
                feederKd.get());
        tryUntilOk(5, () -> feeder.getConfigurator().apply(feederConfig, 0.25));

        var intakeLauncherConfig = new TalonFXConfiguration();
        intakeLauncherConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        intakeLauncherConfig.CurrentLimits.SupplyCurrentLimit = intakeLauncherCurrentLimit;
        intakeLauncherConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        intakeLauncherConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        intakeLauncherConfig.Feedback.SensorToMechanismRatio = intakeLauncherMotorReduction;
        intakeLauncherConfig.Slot0 = createSlot0Configs(
                intakeLauncherKs.get(),
                intakeLauncherKv.get(),
                intakeLauncherKa.get(),
                intakeLauncherKp.get(),
                intakeLauncherKi.get(),
                intakeLauncherKd.get());
        tryUntilOk(5, () -> intakeLauncher.getConfigurator().apply(intakeLauncherConfig, 0.25));

        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0,
                feederPositionRot,
                feederVelocityRotPerSec,
                feederAppliedVolts,
                feederCurrentAmps,
                intakeLauncherPositionRot,
                intakeLauncherVelocityRotPerSec,
                intakeLauncherAppliedVolts,
                intakeLauncherCurrentAmps);
        ParentDevice.optimizeBusUtilizationForAll(feeder, intakeLauncher);
    }

    @Override
    public void updateInputs(SuperstructureIOInputs inputs) {
        BaseStatusSignal.refreshAll(
                feederPositionRot,
                feederVelocityRotPerSec,
                feederAppliedVolts,
                feederCurrentAmps,
                intakeLauncherPositionRot,
                intakeLauncherVelocityRotPerSec,
                intakeLauncherAppliedVolts,
                intakeLauncherCurrentAmps);

        inputs.feederPositionRot = feederPositionRot.getValueAsDouble();
        inputs.feederVelocityRotPerSec = feederVelocityRotPerSec.getValueAsDouble();
        inputs.feederAppliedVolts = feederAppliedVolts.getValueAsDouble();
        inputs.feederCurrentAmps = feederCurrentAmps.getValueAsDouble();
        inputs.intakeLauncherPositionRot = intakeLauncherPositionRot.getValueAsDouble();
        inputs.intakeLauncherVelocityRotPerSec = intakeLauncherVelocityRotPerSec.getValueAsDouble();
        inputs.intakeLauncherVelocityValid = intakeLauncherVelocityRotPerSec.getStatus().isOK();
        inputs.intakeLauncherAppliedVolts = intakeLauncherAppliedVolts.getValueAsDouble();
        inputs.intakeLauncherCurrentAmps = intakeLauncherCurrentAmps.getValueAsDouble();
    }

    @Override
    public void setFeederVoltage(double volts) {
        feeder.setControl(feederVoltageRequest.withOutput(volts));
    }

    @Override
    public void setIntakeLauncherVoltage(double volts) {
        intakeLauncher.setControl(intakeLauncherVoltageRequest.withOutput(volts));
    }

    @Override
    public void setFeederVelocity(double velocityRotPerSec) {
        feeder.setControl(feederVelocityRequest.withVelocity(velocityRotPerSec));
    }

    @Override
    public void setIntakeLauncherVelocity(double velocityRotPerSec) {
        intakeLauncher.setControl(
                intakeLauncherVelocityRequest.withVelocity(velocityRotPerSec));
    }

    @Override
    public void setFeederPID(double kS, double kV, double kA, double kP, double kI, double kD) {
        tryUntilOk(5, () -> feeder.getConfigurator().apply(createSlot0Configs(kS, kV, kA, kP, kI, kD), 0.25));
    }

    @Override
    public void setIntakeLauncherPID(double kS, double kV, double kA, double kP, double kI, double kD) {
        tryUntilOk(5, () -> intakeLauncher.getConfigurator().apply(createSlot0Configs(kS, kV, kA, kP, kI, kD), 0.25));
    }

    private static Slot0Configs createSlot0Configs(
            double kS, double kV, double kA, double kP, double kI, double kD) {
        var slot0 = new Slot0Configs();
        slot0.kS = kS;
        slot0.kV = kV;
        slot0.kA = kA;
        slot0.kP = kP;
        slot0.kI = kI;
        slot0.kD = kD;
        return slot0;
    }

    @Override
    public void stop() {
        feeder.setControl(coastRequest);
        intakeLauncher.setControl(coastRequest);
    }
}

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class CoralShooterSubsystem extends SubsystemBase {
  SparkMax m_CoralShooterMotor = new SparkMax(24, MotorType.kBrushed);
  SparkMaxConfig m_CoralShooterConfig = new SparkMaxConfig();

  TalonFX m_AlgaeEjectorMotorX44 = new TalonFX(25, "rio");

  DigitalInput m_CoralShooterProximitySensor = new DigitalInput(7);
  boolean m_IntakeMode = false;

  /** Creates a new CoralShooterSubsystem. */
  public CoralShooterSubsystem() {

    /* ------ CODE FOR OLD ALGAE EJECTOR - do not delete ------
     * m_AlgaeEjectorConfig.inverted(false); // ALPHA DIFF
     * m_AlgaeEjectorConfig.idleMode(IdleMode.kBrake);
     * m_AlgaeEjectorConfig.secondaryCurrentLimit(Constants.MotorConstants.CURRENT_LIMIT);
     */

    m_CoralShooterConfig.inverted(true);
    m_CoralShooterConfig.idleMode(IdleMode.kBrake);
    m_CoralShooterConfig.secondaryCurrentLimit(Constants.MotorConstants.CURRENT_LIMIT);
    m_CoralShooterMotor.configure(
        (SparkBaseConfig) m_CoralShooterConfig,
        SparkBase.ResetMode.kResetSafeParameters,
        SparkBase.PersistMode.kPersistParameters);

    /* ------ CODE FOR OLD ALGAE EJECTOR - do not delete ------
     * m_AlgaeEjectorMotor.configure( // ALPHA DIFF
     *     (SparkBaseConfig) m_AlgaeEjectorConfig,
     *     SparkBase.ResetMode.kResetSafeParameters,
     *     SparkBase.PersistMode.kPersistParameters);
    */

    MotorOutputConfigs m_AlgaeEjectorConfigX44 =
        new MotorOutputConfigs()
            .withInverted(InvertedValue.CounterClockwise_Positive)
            .withNeutralMode(NeutralModeValue.Brake);

    TalonFXConfiguration m_configuratiConfiguration =
        new TalonFXConfiguration()
            .withMotorOutput(m_AlgaeEjectorConfigX44)
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Constants.MotorConstants.CURRENT_LIMIT_X44)
                    .withStatorCurrentLimitEnable(true));

    m_AlgaeEjectorMotorX44.getConfigurator().apply(m_configuratiConfiguration);
  }

  @Override
  public void periodic() {

    // This method will be called once per scheduler run
    Logger.recordOutput("AllSensors/Coral/BeamBreakDetect", m_CoralShooterProximitySensor.get());
    Logger.recordOutput(
        "AllSensors/Coral/EjectorMotorTemp",
        m_AlgaeEjectorMotorX44.getDeviceTemp().getValueAsDouble());
    Logger.recordOutput(
        "AllSensors/Coral/EjectorMotorStatorCurrentAmps",
        m_AlgaeEjectorMotorX44.getStatorCurrent().getValueAsDouble());
  }

  public void setCoralInputSpeed(double coralPower) {
    m_CoralShooterMotor.set(coralPower);
  }

  public boolean getCoralShooterProximitySensor() {
    return m_CoralShooterProximitySensor.get();
  }

  public void setAlgaeEject(double algaeEjectorPower) {
    /* ------ CODE FOR OLD ALGAE EJECTOR - do not delete ------
     * m_AlgaeEjectorMotor.set(algaeEjectorPower);
     */

    m_AlgaeEjectorMotorX44.set(algaeEjectorPower);
  }
}

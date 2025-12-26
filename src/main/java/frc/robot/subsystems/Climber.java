// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.wpilibj.Relay;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class Climber extends SubsystemBase {
  private TalonFX m_ClimberMotor = new TalonFX(21, "rio");
  private Relay m_Relay = new Relay(0, Relay.Direction.kBoth);
  private final PositionVoltage m_PositionVoltage = new PositionVoltage(0).withSlot(0);
  private NeutralOut m_Brake;
  private Servo m_Servo = new Servo(8);

  /** Creates a new Climber. */
  public Climber() {

    MotorOutputConfigs newMotorOutputConfig =
        new MotorOutputConfigs().withInverted(InvertedValue.CounterClockwise_Positive);
    double Kp = 3.4; // 2.4;
    double Ki = 0.0;
    double Kd = 0.0;
    Slot0Configs m_Slot0Configs = new Slot0Configs();
    m_Slot0Configs.kP = Kp;
    m_Slot0Configs.kI = Ki;
    m_Slot0Configs.kD = Kd;

    TalonFXConfiguration m_configuratiConfiguration =
        new TalonFXConfiguration()
            .withMotorOutput(newMotorOutputConfig)
            .withSlot0(m_Slot0Configs)
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Constants.MotorConstants.CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true));

    m_ClimberMotor.getConfigurator().apply(m_configuratiConfiguration);

    // m_PositionVoltage = new PositionVoltage(0).withSlot(0);
    m_Brake = new NeutralOut();

    resetEncoder();
    move(0.0);
  }

  public void relayOn() {
    m_Relay.set(Relay.Value.kOn);
  }

  public void relayOff() {
    m_Relay.set(Relay.Value.kOff);
  }

  public void resetEncoder() {
    m_ClimberMotor.setPosition(0);
  }

  public void stop() {
    m_ClimberMotor.setControl(m_Brake);
  }

  public void move(double speed) {
    m_ClimberMotor.set(speed);
  }

  public void climbWithPID(double rotations) {
    m_ClimberMotor.setControl(m_PositionVoltage.withPosition(rotations));
  }

  public void moveServo(double angle) {
    m_Servo.setAngle(angle);
  }

  public void resetServo() {
    moveServo(Constants.ClimberConstants.CLIMBER_SERVO_RESET_ANGLE);
  }

  public void releaseFunnel() {
    moveServo(Constants.ClimberConstants.CLIMBER_SERVO_RELEASE_HOPPER);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    Logger.recordOutput(
        "AllSensors/Climber/Position", m_ClimberMotor.getPosition().getValueAsDouble());
  }
}

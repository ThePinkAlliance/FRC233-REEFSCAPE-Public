// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.configs.ClosedLoopRampsConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Encoder;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class ElevatorSubsystem extends SubsystemBase {
  private TalonFX m_ElevatorMotor = new TalonFX(20, "canivore1");
  private DigitalInput m_ElevatorBottomMagneticSwitch = new DigitalInput(5);
  private DigitalInput m_ElevatorTopMagneticSwitch = new DigitalInput(6);
  private Encoder m_ElevatorEncoder = new Encoder(3, 4);
  private PIDController m_ElevatorPID;
  public double kMinOutput, kMaxOutput;
  private double m_SetPoint;
  private double m_CurrentDistance;
  /** Creates a new ElevatorSubsystem. */
  public ElevatorSubsystem() {

    m_ElevatorPID =
        new PIDController(
            Constants.ElevatorConstants.ELEVATOR_PIVOT_PID_kP,
            Constants.ElevatorConstants.ELEVATOR_PIVOT_PID_kI,
            Constants.ElevatorConstants.ELEVATOR_PIVOT_PID_kD);
    
    m_ElevatorEncoder.setReverseDirection(true);
    m_ElevatorPID.setIZone(200);

    ClosedLoopRampsConfigs newClosedLoopRamps =
        new ClosedLoopRampsConfigs().withDutyCycleClosedLoopRampPeriod(.25);
    MotorOutputConfigs newMotorOutputConfig =
        new MotorOutputConfigs().withInverted(InvertedValue.Clockwise_Positive); // ALPHA DIFF
    TalonFXConfiguration m_configuratiConfiguration =
        new TalonFXConfiguration()
            .withClosedLoopRamps(newClosedLoopRamps)
            .withMotorOutput(newMotorOutputConfig)
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(Constants.MotorConstants.CURRENT_LIMIT)
                    .withStatorCurrentLimitEnable(true)); // ALPHA DIFF
    m_ElevatorMotor.getConfigurator().apply(m_configuratiConfiguration);
  }

  public void resetElevatorEncoder() {
    m_ElevatorEncoder.reset();
    System.out.println("RESET EE");
  }

  public boolean getElevatorTopSwitch() {
    return !m_ElevatorTopMagneticSwitch.get();
  }

  public boolean getElevatorBottomSwitch() {
    return !m_ElevatorBottomMagneticSwitch.get();
  }

  public double getElevatorEncPos() {
    return m_ElevatorEncoder.get();
  }

  public Command resetEE() {
    return runOnce(
        () -> {
          resetElevatorEncoder();
        });
  }

  @Override
  public void periodic() {

    // Telemetry
    Logger.recordOutput("AllSensors/Elevator/ElevatorEncodeREV", m_ElevatorEncoder.get());
    Logger.recordOutput("AllSensors/Elevator/BottomMagneticSwitch", getElevatorBottomSwitch());
    Logger.recordOutput("AllSensors/Elevator/TopMagneticSwitch", getElevatorTopSwitch());
    Logger.recordOutput(
        "AllSensors/Elevator/ElevatorMotorCurrent",
        m_ElevatorMotor.getStatorCurrent().getValueAsDouble());
    Logger.recordOutput("AllSensors/Elevator/setPoint", m_SetPoint);
    Logger.recordOutput("AllSensors/Elevator/currentDistance", m_CurrentDistance);
  }


  public void movePivotWithPID(double currentDistance, double setPoint) {
    m_SetPoint = setPoint;
    m_CurrentDistance = currentDistance;
    double power = m_ElevatorPID.calculate(currentDistance, setPoint);
    
    m_ElevatorMotor.set(
        MathUtil.clamp(
            power,
            Constants.ElevatorConstants.ELEVATOR_PIVOT_PID_CLAMP_MIN,
            Constants.ElevatorConstants.ELEVATOR_PIVOT_PID_CLAMP_MAX));
  }

  public boolean movePivotWithPIDAtTarget() {
    return m_ElevatorPID.atSetpoint();
  }

  public void moveElevator(double power) {
    m_ElevatorMotor.set(power);
  }
}

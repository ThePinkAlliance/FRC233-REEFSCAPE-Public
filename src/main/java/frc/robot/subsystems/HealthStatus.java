// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.hal.can.CANStatus;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class HealthStatus extends SubsystemBase {
  CANStatus m_CANStatus = null;
  /** Creates a new HealthStatus. */
  public HealthStatus() {
    m_CANStatus = new CANStatus();
  }

  public double getCANBusUtilization() {
    return m_CANStatus.percentBusUtilization;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}

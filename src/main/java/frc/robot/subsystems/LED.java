// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LEDEnum;

public class LED extends SubsystemBase {
  /** Creates a new LED. */
  Spark led = null;

  public LED() {
    led = new Spark(9);
  }

  public void setColor(LEDEnum color) {
    led.set(color.color());
  }

  public void ledDefaultLogic(
      boolean coralDetected, boolean algaeDetected, boolean canError, double matchTime) {
    // In priority order
    if (canError) {
      setColor(LEDEnum.CANBUSERROR);
    } else if (matchTime != -1.0 && matchTime < 31.0) {
      if (matchTime > 20.0) {
        setColor(LEDEnum.ENDGAME30);
      } else if (matchTime > 10.0) {
        setColor(LEDEnum.ENDGAME20);
      } else if (matchTime > 5.0) {
        setColor(LEDEnum.ENDGAME10);
      } else if (matchTime > 0) {
        setColor(LEDEnum.ENDGAME05);
      }
    } else {
      // Coral Loaded Indicator
      if (coralDetected) {
        setColor(LEDEnum.CORALPRESENT);
      } else {
        setColor(LEDEnum.OFF);
      }
    }
  }

  @Override
  public void periodic() {}
}

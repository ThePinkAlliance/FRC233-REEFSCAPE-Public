package frc.robot;
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

import frc.robot.Constants.LEDConstants;

public enum LEDEnum {
  OFF(LEDConstants.SOLID_PINK),
  CORALPRESENT(LEDConstants.SOLID_BLUE),
  ALGAEPRESENT(LEDConstants.SOLID_GREEN),
  ENDGAME30(LEDConstants.STROBE_BLUE),
  ENDGAME20(LEDConstants.STROBE_WHITE),
  ENDGAME10(LEDConstants.STROBE_GOLD),
  ENDGAME05(LEDConstants.STROBE_RED),
  CANBUSERROR(LEDConstants.SOLID_RED);

  private final double m_color;

  LEDEnum(double color) {
    this.m_color = color;
  }

  public double color() {
    return this.m_color;
  }
}

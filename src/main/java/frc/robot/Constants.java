// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kTowerControllerPort = 1;
  }

  public static class MotorConstants {
    public static final double CURRENT_LIMIT = 60;
    public static final double CURRENT_LIMIT_X44 = 30;
  }

  public static class AlgaeIntakeConstants {
    public static final double ALGAE_PIVOT_PID_TOLERANCE = 5.0;
    public static final double ALGAE_PIVOT_PID_CLAMP_MAX = 0.20;
    public static final double ALGAE_PIVOT_PID_CLAMP_MIN = -0.20;
    public static final double STARTING_POSITION = 0;
    public static final double STOW_POSITION = 100;
    public static final double STOW_POSITION_WITH_ALGAE = 180;
    public static final double EXTENDED_POSITION = 550;
    public static final double ALGAE_SCORE_SPEED = 0.75;
    public static final double ALGAE_COLLECT_SPEED = -0.50;
    public static final double CLIMB_POSITION = 522;
  }

  public static class ElevatorConstants {
    public static final double ELEVATOR_PIVOT_PID_TOLERANCE = 5.0;
    public static final double ELEVATOR_PIVOT_PID_CLAMP_MAX = 0.750;
    public static final double ELEVATOR_PIVOT_PID_CLAMP_MIN = -0.750;
    public static final double STARTING_POSITION = 0;
    public static final double LEVEL1_POSITION = 740;
    public static final double LEVEL2_POSITION = 2650;
    public static final double LEVEL3_POSITION = 6100;
    public static final double LEVEL4_POSITION = 11950;
    public static final double ALGAE_EJECT_LEVEL2_POSITION = 0; // 1260 old algae ejector;
    public static final double ELEVATOR_INTAKE_POSITION = 0;
    // 1260; // 1365 original //tuned in pit 3/14/25 // SLF tuned on March 3
    // 2025
    // 660; // ALPHA DIFF Same as LEVEL1_POSITION;
    public static final double ALGAE_EJECT_LEVEL3_POSITION = 3830;
    public static final double BARGE_SCORE_POSITION = 12180;
    public static final double CLIMB_POSITION = 50;
    public static final double LIMIT_TOP_POSITION = 12175;
    public static final double ELEVATOR_PIVOT_PID_kP = 0.00045;
    public static final double ELEVATOR_PIVOT_PID_kI = 0.003;
    public static final double ELEVATOR_PIVOT_PID_kD = 0.0;
  }

  public static class CoralConstants {
    public static final double CORAL_ALGAE_EJECT_SPEED = -1.0;
    public static final double CORAL_ALGAE_EJECT_HOLD = -0.20;
    public static final double CORAL_EJECT_TRIGGER_MINIMUM = 0.20;
    public static final double CORAL_INTAKE_TRIGGER_MINIMUM = 0.20;
    public static final double CORAL_BARGE_TRIGGER_MINIMUM = 0.20;
    public static final double CORAL_EJECT_SPEED = 1.00;
    public static final double CORAL_EJECT_ULTRA_SPEED = 1.00;
    public static final double CORAL_EJECT_POSITION4_SPEED = 0.50;
    public static final double CORAL_EJECT_POSITION3_SPEED = CORAL_EJECT_ULTRA_SPEED;
    public static final double CORAL_EJECT_POSITION2_SPEED = CORAL_EJECT_ULTRA_SPEED;
    public static final double CORAL_EJECT_POSITION1_SPEED = 0.30;
    public static final double CORAL_INTAKE_SPEED = 0.55;
    public static final double CORAL_HELPER_SPEED = 0.20;
    public static final double CORAL_ALGAE_BARGE_SCORE = 1.0;
  }

  public static class ClimberConstants {
    public static final double CLIMBER_TRIGGER_MINIMUM = 0.20;
    public static final double CLIMBER_CLAMP_UP = 0.60;
    public static final double CLIMBER_CLAMP_DOWN = -0.0;
    public static final double CLIMBER_ROTATIONS = 400;
    public static final double CLIMBER_ROTATIONS_NEW = 288;
    public static final double CLIMBER_ROTATIONS_PRIME = 77;
    public static final double CLIMBER_SERVO_RESET_ANGLE = 0;
    public static final double CLIMBER_SERVO_RELEASE_HOPPER = 20;
  }

  public static class LEDConstants {
    public static final double STROBE_BLUE = -0.09;
    public static final double STROBE_RED = -0.11;
    public static final double SOLID_BLUE = 0.87;
    public static final double SOLID_PINK = 0.57;
    public static final double STROBE_WHITE = -0.05;
    public static final double STROBE_GOLD = -0.07;
    public static final double SOLID_RED = 0.61;
    public static final double SOLID_GOLD = 0.67;
    public static final double SOLID_WHITE = 0.93;
    public static final double SOLID_BLACK = 0.99;
    public static final double RAINBOW = -0.99;
    public static final double SOLID_GREEN = 0.75;
    public static final double SOLID_VIOLET = 0.89;
  }
}

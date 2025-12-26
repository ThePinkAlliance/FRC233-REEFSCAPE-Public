// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.autos;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoScoreCoral extends Command {
  ElevatorSubsystem m_ElevatorSubsystem = null;
  CoralShooterSubsystem m_CoralShooterSubsystem = null;
  double m_Power = 0.0;
  double m_Position = 0.0;
  double m_speed;
  boolean m_scoringCondition;

  /** Creates a new ElevateToPosition. */
  public AutoScoreCoral(
      ElevatorSubsystem elevator,
      CoralShooterSubsystem coralShooterSubsystem,
      double position,
      double speed,
      boolean isSupposedToScore) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_ElevatorSubsystem = elevator;
    m_Position = position;
    m_CoralShooterSubsystem = coralShooterSubsystem;
    m_speed = speed;
    m_scoringCondition = isSupposedToScore;
    addRequirements(m_ElevatorSubsystem, m_CoralShooterSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_ElevatorSubsystem.movePivotWithPID(m_ElevatorSubsystem.getElevatorEncPos(), m_Position);
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", true);

    if (m_ElevatorSubsystem.getElevatorEncPos() > m_Position - 50 && m_scoringCondition) {
      m_CoralShooterSubsystem.setCoralInputSpeed(m_speed);
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_ElevatorSubsystem.moveElevator(0);
    m_CoralShooterSubsystem.setCoralInputSpeed(0);
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", false);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return !m_CoralShooterSubsystem.getCoralShooterProximitySensor();
  }
}

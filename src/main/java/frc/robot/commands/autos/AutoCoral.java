// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.autos;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoCoral extends Command {
  ElevatorSubsystem m_ElevatorSubsystem = null;
  CoralShooterSubsystem m_CoralShooterSubsystem = null;
  double m_Speed = 0.0;
  double m_Position = 0.0;
  Timer m_IdleTimer = new Timer();
  double m_StartTime = 0.0;
  double m_PreviousHeight = 0.0;
  double m_CurrentHeight = 0.0;

  /** Creates a new ElevateToPosition. */
  public AutoCoral(
      ElevatorSubsystem elevator, CoralShooterSubsystem coral, double position, double speed) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_ElevatorSubsystem = elevator;
    m_CoralShooterSubsystem = coral;
    m_Position = position;
    m_Speed = speed;

    addRequirements(m_ElevatorSubsystem, m_CoralShooterSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    m_IdleTimer.reset();
    m_IdleTimer.start();
    m_CurrentHeight = m_ElevatorSubsystem.getElevatorEncPos();
    m_PreviousHeight = m_CurrentHeight;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    m_ElevatorSubsystem.movePivotWithPID(m_ElevatorSubsystem.getElevatorEncPos(), m_Position);
    m_CurrentHeight = m_ElevatorSubsystem.getElevatorEncPos();
    boolean atTarget = m_ElevatorSubsystem.movePivotWithPIDAtTarget();
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", true);
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition At Target", atTarget);

    if (m_ElevatorSubsystem.getElevatorEncPos() > 4925) {
      m_CoralShooterSubsystem.setCoralInputSpeed(m_Speed);
    }

    if (m_CoralShooterSubsystem.getCoralShooterProximitySensor() == false) {
      m_CoralShooterSubsystem.setCoralInputSpeed(0);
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
    return false;
  }
}

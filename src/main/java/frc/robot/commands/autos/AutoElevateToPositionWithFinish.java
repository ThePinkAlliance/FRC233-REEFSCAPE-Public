// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.autos;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ElevatorSubsystem;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoElevateToPositionWithFinish extends Command {
  ElevatorSubsystem m_ElevatorSubsystem = null;
  double m_Power = 0.0;
  double m_Position = 0.0;

  /** Creates a new ElevateToPosition. */
  public AutoElevateToPositionWithFinish(ElevatorSubsystem elevator, double position) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_ElevatorSubsystem = elevator;
    m_Position = position;
    addRequirements(m_ElevatorSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_ElevatorSubsystem.movePivotWithPID(m_ElevatorSubsystem.getElevatorEncPos(), m_Position);
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", true);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_ElevatorSubsystem.moveElevator(0);
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", false);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    double currentPos = m_ElevatorSubsystem.getElevatorEncPos();
    double tolerance = 50;
    double delta = Math.abs(m_Position - currentPos);
    return (delta < tolerance);
  }
}

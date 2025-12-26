// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ElevateToPositionManualBarge extends Command {
  ElevatorSubsystem m_ElevatorSubsystem = null;
  CoralShooterSubsystem m_CoralShooterSubsystem = null;
  BooleanSupplier m_Score;

  /** Creates a new ElevateToPosition. */
  public ElevateToPositionManualBarge(
      ElevatorSubsystem elevator, CoralShooterSubsystem coral, BooleanSupplier score) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_ElevatorSubsystem = elevator;
    m_CoralShooterSubsystem = coral;
    m_Score = score;
    addRequirements(m_ElevatorSubsystem, m_CoralShooterSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_ElevatorSubsystem.movePivotWithPID(
        m_ElevatorSubsystem.getElevatorEncPos(), Constants.ElevatorConstants.BARGE_SCORE_POSITION);
    if (m_Score.getAsBoolean() == true) {
      m_CoralShooterSubsystem.setAlgaeEject(Constants.CoralConstants.CORAL_ALGAE_BARGE_SCORE);
    } else {
      m_CoralShooterSubsystem.setAlgaeEject(Constants.CoralConstants.CORAL_ALGAE_EJECT_HOLD);
    }
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", true);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_ElevatorSubsystem.moveElevator(0);
    m_CoralShooterSubsystem.setAlgaeEject(0);
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", false);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

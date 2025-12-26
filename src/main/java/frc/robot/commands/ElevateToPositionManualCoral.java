// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ElevateToPositionManualCoral extends Command {
  ElevatorSubsystem m_ElevatorSubsystem = null;
  CoralShooterSubsystem m_CoralShooterSubsystem = null;
  DoubleSupplier m_Score;
  double m_Position = 0.0;

  /** Creates a new ElevateToPosition. */
  public ElevateToPositionManualCoral(
      ElevatorSubsystem elevator,
      double position,
      CoralShooterSubsystem coral,
      DoubleSupplier score) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_ElevatorSubsystem = elevator;
    m_CoralShooterSubsystem = coral;
    m_Position = position;
    m_Score = score;
    addRequirements(m_ElevatorSubsystem, m_CoralShooterSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_ElevatorSubsystem.movePivotWithPID(m_ElevatorSubsystem.getElevatorEncPos(), m_Position);
    if (m_Score.getAsDouble() > Constants.CoralConstants.CORAL_INTAKE_TRIGGER_MINIMUM) {
      double coralSpeed = 0.0;
      /* Help coral eject using the algae remover (mostly for L4)
       *  ------ USED WITH OLD ALGAE EJECTOR - do not delete ------
       * m_CoralShooterSubsystem.setAlgaeEject(Constants.CoralConstants.CORAL_HELPER_SPEED);
       */
      if (m_Position == Constants.ElevatorConstants.LEVEL4_POSITION) {
        coralSpeed = Constants.CoralConstants.CORAL_EJECT_POSITION4_SPEED;
      } else if (m_Position == Constants.ElevatorConstants.LEVEL3_POSITION) {
        coralSpeed = Constants.CoralConstants.CORAL_EJECT_POSITION3_SPEED;
      } else if (m_Position == Constants.ElevatorConstants.LEVEL2_POSITION) {
        coralSpeed = Constants.CoralConstants.CORAL_EJECT_POSITION2_SPEED;
      } else if (m_Position == Constants.ElevatorConstants.LEVEL1_POSITION) {
        coralSpeed = Constants.CoralConstants.CORAL_EJECT_POSITION1_SPEED;
      } else {
        coralSpeed = Constants.CoralConstants.CORAL_EJECT_ULTRA_SPEED;
      }
      m_CoralShooterSubsystem.setCoralInputSpeed(coralSpeed);
    } else {
      m_CoralShooterSubsystem.setCoralInputSpeed(0.0);
      m_CoralShooterSubsystem.setAlgaeEject(Constants.CoralConstants.CORAL_ALGAE_EJECT_HOLD);
    }
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", true);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_ElevatorSubsystem.moveElevator(0);
    m_CoralShooterSubsystem.setCoralInputSpeed(0.0);
    m_CoralShooterSubsystem.setAlgaeEject(0);
    Logger.recordOutput("AllSensors/Elevator/ElevateToPosition Is Running", false);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

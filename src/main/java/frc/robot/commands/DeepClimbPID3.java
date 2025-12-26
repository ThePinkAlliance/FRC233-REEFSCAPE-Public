// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.AlgaeIntake;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class DeepClimbPID3 extends Command {
  Climber m_Climber = null;
  ElevatorSubsystem m_ElevatorSubsystem = null;
  AlgaeIntake m_AlgaeIntake = null;
  CoralShooterSubsystem m_Coral = null;
  Timer m_SolenoidTimer = null;
  boolean m_StartClimb = false;
  double m_rotations = 0.0;
  BooleanSupplier m_PerformClimb;

  /** Creates a new DeepClimb. */
  public DeepClimbPID3(
      Climber climber,
      ElevatorSubsystem elevator,
      AlgaeIntake algaeIntake,
      CoralShooterSubsystem coral,
      BooleanSupplier performClimb,
      double rotations) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_Climber = climber;
    m_ElevatorSubsystem = elevator;
    m_AlgaeIntake = algaeIntake;
    m_Coral = coral;
    m_SolenoidTimer = new Timer();
    m_PerformClimb = performClimb;
    m_rotations = rotations;
    addRequirements(m_Climber, m_ElevatorSubsystem, m_AlgaeIntake, m_Coral);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    // climb cannot start yet
    m_StartClimb = false;

    // Place AlgaeIntake out of the way
    m_AlgaeIntake.movePivotWithPID(
        m_AlgaeIntake.getPivotEncoderPos(), Constants.AlgaeIntakeConstants.STARTING_POSITION);

    // Ensure elevator is all the way down
    m_ElevatorSubsystem.movePivotWithPID(
        m_ElevatorSubsystem.getElevatorEncPos(), Constants.ElevatorConstants.CLIMB_POSITION);

    // Start Timer
    m_SolenoidTimer.reset();
    m_SolenoidTimer.start();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (m_SolenoidTimer.hasElapsed(1) == true) {

      if (m_SolenoidTimer.hasElapsed(2.2) == false) {
        m_Climber.releaseFunnel();

      } else {

        m_Coral.setCoralInputSpeed(0);
        m_AlgaeIntake.movePivot(0);
        m_StartClimb = true;
        m_Climber.climbWithPID(Constants.ClimberConstants.CLIMBER_ROTATIONS_PRIME);
      }

      if (m_ElevatorSubsystem.getElevatorBottomSwitch() == true) {
        m_ElevatorSubsystem.moveElevator(0.0);
      }

      Logger.recordOutput("AllSensors/Climber/Executing", true);
    }

    if (m_StartClimb == true
        && m_SolenoidTimer.hasElapsed((1.5))
        && m_PerformClimb.getAsBoolean()) {
          
      m_Climber.climbWithPID(m_rotations);
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_Climber.move(0.0);
    m_Climber.relayOff();
    m_ElevatorSubsystem.moveElevator(0);
    m_Coral.setCoralInputSpeed(0);
    m_AlgaeIntake.movePivot(0);
    m_AlgaeIntake.spinWheels(0);
    m_SolenoidTimer.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

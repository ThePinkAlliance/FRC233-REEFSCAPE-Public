// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CoralShooterSubsystem;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class DefaultEjectAlgaeCmd extends Command {
  CoralShooterSubsystem m_coralShooterSubsystem;
  double m_ejectSpeed;
  /** Creates a new DefaultEjectAlgaeCmd. */
  public DefaultEjectAlgaeCmd(CoralShooterSubsystem coralShooterSubsystem, double ejectSpeed) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_coralShooterSubsystem = coralShooterSubsystem;
    m_ejectSpeed = ejectSpeed;

    addRequirements(m_coralShooterSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_coralShooterSubsystem.setAlgaeEject(m_ejectSpeed);
    Logger.recordOutput("AllSensors/Coral/AlgaeEjector Speed", m_ejectSpeed);
  }
  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_coralShooterSubsystem.setAlgaeEject(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

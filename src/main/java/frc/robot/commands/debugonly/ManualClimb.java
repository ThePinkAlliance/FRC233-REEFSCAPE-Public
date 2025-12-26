// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.debugonly;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Climber;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ManualClimb extends Command {

  Climber m_Climber = null;
  DoubleSupplier m_Power;

  /** Creates a new ManualClimb. */
  public ManualClimb(Climber climberSubsystem, DoubleSupplier power) {
    // Use addRequirements() here to declare subsystem dependencies.
    m_Power = power;
    m_Climber = climberSubsystem;
    addRequirements(m_Climber);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double power = m_Power.getAsDouble();
    Logger.recordOutput("AllSensors/Climber/ManualClimberPower", power);
    m_Climber.move(power);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    // m_Climber.move(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.LED;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class LEDDefault extends Command {
  LED m_Led = null;
  BooleanSupplier m_coralDetected;
  BooleanSupplier m_algaeDetected;
  BooleanSupplier m_canError;
  DoubleSupplier m_matchTime;

  /** Creates a new LEDDefault. */
  public LEDDefault(
      LED led,
      BooleanSupplier coralDetected,
      BooleanSupplier algaeDetected,
      BooleanSupplier canError,
      DoubleSupplier matchTime) {
    m_Led = led;
    m_coralDetected = coralDetected;
    m_algaeDetected = algaeDetected;
    m_canError = canError;
    m_matchTime = matchTime;
    addRequirements(m_Led);

    // Use addRequirements() here to declare subsystem dependencies.
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    // System.out.println("Game Time: " + m_matchTime.getAsDouble());
    m_Led.ledDefaultLogic(
        m_coralDetected.getAsBoolean(),
        m_algaeDetected.getAsBoolean(),
        m_canError.getAsBoolean(),
        m_matchTime.getAsDouble());
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}

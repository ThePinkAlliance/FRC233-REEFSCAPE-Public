// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.CoralConstants;
import frc.robot.commands.CollectAlgae;
import frc.robot.commands.DeepClimb;
import frc.robot.commands.DeepClimbPID3;
import frc.robot.commands.DefaultEjectAlgaeCmd;
import frc.robot.commands.EjectAlgae;
import frc.robot.commands.ElevateToPosition;
import frc.robot.commands.ElevateToPositionManualBarge;
import frc.robot.commands.ElevateToPositionManualCoral;
import frc.robot.commands.IntakeCoral;
import frc.robot.commands.LEDDefault;
import frc.robot.commands.ScoreAlgae;
import frc.robot.commands.StowAlgae;
import frc.robot.commands.WaitForCoral;
import frc.robot.commands.autos.AutoElevateToPositionWithFinish;
import frc.robot.commands.autos.AutoScoreCoral;
import frc.robot.subsystems.AlgaeIntake;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.LED;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/*
 * Command Factory for easy access to mechanism functions and utilities
 */

public class ReefscapeCommandFactory {
  ElevatorSubsystem m_ElevatorSubsystem = null;
  CoralShooterSubsystem m_CoralShooterSubsystem = null;
  AlgaeIntake m_AlgaeIntake = null;
  Climber m_Climber = null;
  LED m_Led = null;
  DoubleSupplier m_CoralTrigger;

  public ReefscapeCommandFactory(
      ElevatorSubsystem elevator,
      CoralShooterSubsystem coral,
      AlgaeIntake algae,
      Climber climber,
      LED led,
      DoubleSupplier coralTrigger) {
    m_ElevatorSubsystem = elevator;
    m_CoralShooterSubsystem = coral;
    m_AlgaeIntake = algae;
    m_Climber = climber;
    m_Led = led;
    m_CoralTrigger = coralTrigger;
  }

  public Command doNothing() {
    return Commands.none();
  }

  public Command waitTimeInSeconds(double seconds) {
    return Commands.waitSeconds(seconds);
  }

  /*
   * ---------- REEF SCORING ----------
   */
  
   public Command coralIntake(double speed) {
    // Got to collection starting point, spin intake wheels simultaneously
    return elevatorStow()
        .alongWith(new IntakeCoral(m_CoralShooterSubsystem, speed, m_CoralTrigger));
  }
  
  public Command autoReefLevelFourScore(boolean score) {
    return new AutoScoreCoral(
        m_ElevatorSubsystem,
        m_CoralShooterSubsystem,
        Constants.ElevatorConstants.LEVEL4_POSITION,
        CoralConstants.CORAL_EJECT_POSITION4_SPEED,
        score);
  }

  public Command autoReefLevelThreeScore(boolean score) {
    return new AutoScoreCoral(
        m_ElevatorSubsystem,
        m_CoralShooterSubsystem,
        Constants.ElevatorConstants.LEVEL3_POSITION,
        CoralConstants.CORAL_EJECT_POSITION3_SPEED,
        score);
  }

  public Command autoReefLevelTwoScore(boolean score) {
    return new AutoScoreCoral(
        m_ElevatorSubsystem,
        m_CoralShooterSubsystem,
        Constants.ElevatorConstants.LEVEL2_POSITION,
        CoralConstants.CORAL_EJECT_POSITION2_SPEED,
        score);
  }

  public Command autoReefLevelOneScore(boolean score) {
    return new AutoScoreCoral(
        m_ElevatorSubsystem,
        m_CoralShooterSubsystem,
        Constants.ElevatorConstants.LEVEL1_POSITION,
        CoralConstants.CORAL_EJECT_POSITION1_SPEED,
        score);
  }

  public Command autoReefLevelFourPreRaise() {
    return new AutoElevateToPositionWithFinish(
        m_ElevatorSubsystem, Constants.ElevatorConstants.LEVEL4_POSITION);
  }

  public Command autoReefLevelThreePreRaise() {
    return new AutoElevateToPositionWithFinish(
        m_ElevatorSubsystem, Constants.ElevatorConstants.LEVEL3_POSITION);
  }

  public Command autoReefLevelTwoPreRaise() {
    return new AutoElevateToPositionWithFinish(
        m_ElevatorSubsystem, Constants.ElevatorConstants.LEVEL2_POSITION);
  }

  public Command reefLevelOne() {
    return new ElevateToPositionManualCoral(
        m_ElevatorSubsystem,
        Constants.ElevatorConstants.LEVEL1_POSITION,
        m_CoralShooterSubsystem,
        m_CoralTrigger);
  }

  public Command reefLevelTwo() {
    return new ElevateToPositionManualCoral(
        m_ElevatorSubsystem,
        Constants.ElevatorConstants.LEVEL2_POSITION,
        m_CoralShooterSubsystem,
        m_CoralTrigger);
  }

  public Command reefLevelThree() {
    return new ElevateToPositionManualCoral(
        m_ElevatorSubsystem,
        Constants.ElevatorConstants.LEVEL3_POSITION,
        m_CoralShooterSubsystem,
        m_CoralTrigger);
  }

  public Command reefLevelFour() {
    return new ElevateToPositionManualCoral(
        m_ElevatorSubsystem,
        Constants.ElevatorConstants.LEVEL4_POSITION,
        m_CoralShooterSubsystem,
        m_CoralTrigger);
  }

  /*
   * ---------- ALGAE SCORING ----------
   */

  public Command algaeLevelTwo() {
    return new ElevateToPosition(
        m_ElevatorSubsystem, Constants.ElevatorConstants.ALGAE_EJECT_LEVEL2_POSITION);
  }

  public Command algaeLevelThree() {
    return new ElevateToPosition(
        m_ElevatorSubsystem, Constants.ElevatorConstants.ALGAE_EJECT_LEVEL3_POSITION);
  }

  public Command reefEjectAlgae(double speed) {
    return new EjectAlgae(m_CoralShooterSubsystem, speed);
  }

  public Command reefEjectAlgaeLevelTwo(double speed) {
    // Got to position , spin ejector wheels simultaneously
    return algaeLevelTwo().alongWith(reefEjectAlgae(speed));
  }

  public Command reefEjectAlgaeLevelThree(double speed) {
    // Got to position , spin ejector wheels simultaneously
    return algaeLevelThree().alongWith(reefEjectAlgae(speed));
  }

  public Command bargeAlgaeScore(BooleanSupplier score) {
    return new ElevateToPositionManualBarge(m_ElevatorSubsystem, m_CoralShooterSubsystem, score);
  }

  public Command algaeScore(double speed) {
    return new ScoreAlgae(m_AlgaeIntake, speed);
  }

  public Command algaeStow() {
    return new StowAlgae(m_AlgaeIntake);
  }

  public Command algaeCollect(double speed) {
    return new CollectAlgae(m_AlgaeIntake, speed);
  }

  /*
   * ---------- UTILS and DEFAULTS ----------
  */

  public Command elevatorStow() {
    return new ElevateToPosition(
        m_ElevatorSubsystem, Constants.ElevatorConstants.ELEVATOR_INTAKE_POSITION);
  }

  public Command elevatorResetEncoder() {
    return m_ElevatorSubsystem.resetEE();
  }

  public Command defaultCoralSubsystemCommand(double speed) {
    return new DefaultEjectAlgaeCmd(m_CoralShooterSubsystem, speed);
  }

  public Command autoWaitForCoral() {
    return new WaitForCoral(m_CoralShooterSubsystem, Constants.CoralConstants.CORAL_INTAKE_SPEED);
  }

  public Command algaeResetEncoder() {
    return m_AlgaeIntake.resetAPE();
  }

  public Command ledMessages() {

    return new LEDDefault(
        m_Led,
        () -> m_CoralShooterSubsystem.getCoralShooterProximitySensor(),
        () -> m_AlgaeIntake.getAlgaeDetected(),
        () -> false,
        () -> Timer.getMatchTime());
  }

  /*
   * ---------- CLIMBING ----------
  */

  public Command climbDeep(DoubleSupplier joystickLAxisY) {
    return new DeepClimb(
        m_Climber, m_ElevatorSubsystem, m_AlgaeIntake, m_CoralShooterSubsystem, joystickLAxisY);
  }

  public Command climbDeepPID(BooleanSupplier m_PerformClimb, double rotations) {
    return new DeepClimbPID3(
        m_Climber,
        m_ElevatorSubsystem,
        m_AlgaeIntake,
        m_CoralShooterSubsystem,
        m_PerformClimb,
        rotations);
  }
}

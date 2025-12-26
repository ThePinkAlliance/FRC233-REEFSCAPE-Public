// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.autos;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Constants;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.drive.Drive;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class autoMovement extends SequentialCommandGroup {
  Drive m_drive;
  boolean isFlipped;
  Pose2d referencePose2d;

  /** Creates a new autoMovement. */
  public autoMovement(Drive drive, ElevatorSubsystem elevator, CoralShooterSubsystem coral) {
    m_drive = drive;
    referencePose2d = new Pose2d();

    isFlipped =
        DriverStation.getAlliance().isPresent()
            && DriverStation.getAlliance().get() == Alliance.Red;

    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
        Commands.sequence(
            resetReferencePose(),
            movmentCommandX(drive, 3, 0, 0, 1),
            // rotateToTargetRad(drive, new Rotation2d(Math.PI)),
            Commands.runOnce(() -> m_drive.stop(), drive),
            new AutoCoral(
                elevator,
                coral,
                Constants.ElevatorConstants.LEVEL1_POSITION,
                Constants.CoralConstants.CORAL_EJECT_ULTRA_SPEED)));
  }

  public ChassisSpeeds chassisSpeedsCreator(double xSpeed, double ySpeed, double rotationalRate) {
    ChassisSpeeds chassisSpeeds = new ChassisSpeeds(xSpeed, ySpeed, rotationalRate);

    return chassisSpeeds;
  }

  public void driveRequest(Drive drive, double xVel, double yVel, double rotationalRate) {
    m_drive.runVelocity(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            chassisSpeedsCreator(xVel, yVel, rotationalRate),
            isFlipped
                ? m_drive.getRotation().plus(new Rotation2d(Math.PI))
                : m_drive.getRotation()));
  }

  public Command movmentCommandX(
      Drive drive, double xVel, double yVel, double rotationalRate, double distanceX) {

    return new RunCommand(() -> driveRequest(drive, xVel, yVel, rotationalRate), drive)
        .until(() -> Math.abs(getCurrentPose2d().getX() - referencePose2d.getX()) > distanceX)
        .andThen(resetReferencePose());
  }

  public Command movmentCommandY(
      Drive drive, double xVel, double yVel, double rotationalRate, double distanceY) {

    return new RunCommand(() -> driveRequest(drive, xVel, yVel, rotationalRate), drive)
        .until(() -> Math.abs(getCurrentPose2d().getY() - referencePose2d.getY()) > distanceY)
        .andThen(resetReferencePose());
  }

  public Command movmentCommandXY(
      Drive drive,
      double xVel,
      double yVel,
      double rotationalRate,
      double distanceX,
      double distanceY) {

    return new RunCommand(() -> driveRequest(drive, xVel, yVel, rotationalRate), drive)
        .until(
            () ->
                Math.abs(getCurrentPose2d().getX() - referencePose2d.getX()) > distanceX
                    && Math.abs(getCurrentPose2d().getY() - referencePose2d.getY()) > distanceY)
        .andThen(resetReferencePose());
  }

  public Command rotateToTargetRad(Drive drive, Rotation2d target) {
    return Commands.run(
            () -> DriveCommands.joystickDriveAtAngle(m_drive, () -> 0, () -> 0, () -> target),
            drive)
        .until(
            () ->
                Math.abs(m_drive.getPose().getRotation().getRadians() - target.getRadians()) < 0.2);
  }

  public Command resetReferencePose() {
    return Commands.runOnce(() -> this.referencePose2d = getReferencePose2d());
  }

  public Pose2d getReferencePose2d() {
    Pose2d pose = new Pose2d();
    pose = m_drive.getPose();
    return pose;
  }

  public Pose2d getCurrentPose2d() {
    return m_drive.getPose();
  }
}

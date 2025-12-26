// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.assist;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.vision.Vision;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoAlign extends Command {
  AprilTagFieldLayout layout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
  Pose3d[] blueReefTags =
      new Pose3d[] {
        layout.getTagPose(17).get(),
        layout.getTagPose(18).get(),
        layout.getTagPose(19).get(),
        layout.getTagPose(20).get(),
        layout.getTagPose(21).get(),
        layout.getTagPose(22).get()
      };
  Pose3d[] redReefTags =
      new Pose3d[] {
        layout.getTagPose(6).get(),
        layout.getTagPose(7).get(),
        layout.getTagPose(8).get(),
        layout.getTagPose(9).get(),
        layout.getTagPose(10).get(),
        layout.getTagPose(11).get()
      };
  ReefSide side;
  Drive drive;
  Vision vision;
  boolean isFinished;
  PIDController x, y;
  PIDController theta;

  /** Creates a new AutoAlignTest. */
  public AutoAlign(ReefSide side, Drive drive, Vision vision) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.drive = drive;
    this.vision = vision;
    this.side = side;
    this.isFinished = false;

    this.x = new PIDController(4, 0, 0);
    this.y = new PIDController(4, 0.1, 0);
    this.theta = new PIDController(2, 0, 0);

    this.y.setTolerance(0.025);
    this.x.setTolerance(0.025);
    this.theta.setTolerance(0.5);

    addRequirements(drive, vision);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    this.isFinished = false;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    Pose2d robotPose = drive.getPose();

    int targetId = vision.getBestId();
    Optional<Pose3d> optionalTag = layout.getTagPose(targetId);

    if (optionalTag.isPresent()) {

      Rotation2d rotation2d = optionalTag.get().getRotation().toRotation2d();
      Pose3d tagPose = layout.getTagPose(targetId).get();
      boolean targetsValid =
          (targetId >= 17 && targetId <= 22) || (targetId >= 6 && targetId <= 11);

      if (targetsValid) {
        // 10.875 is distance from robot origin to front bumper
        double frontPadding = Units.Inches.of(10.875).in(Units.Meter);
        Pose2d targetPose2d =
            new Pose2d(
                tagPose.getX()
                    + (Units.Inch.of(10.875 + 8).in(Units.Meter))
                        * Math.cos(rotation2d.getRadians()),
                tagPose.getY() + frontPadding * Math.sin(rotation2d.getRadians()),
                rotation2d.minus(Rotation2d.k180deg));

        Pose2d tagRelative = robotPose.relativeTo(targetPose2d);
        double leftOffset = Units.Inches.of(6.47).in(Units.Meters);

        double xeffort = x.calculate(tagRelative.getX(), 0);
        double yeffort =
            y.calculate(tagRelative.getY(), side == ReefSide.LEFT ? leftOffset : -leftOffset);
        double thetaeffort = theta.calculate(tagRelative.getRotation().getRadians(), 0);
        ChassisSpeeds speeds = new ChassisSpeeds(xeffort, yeffort, thetaeffort);

        if (x.atSetpoint() && y.atSetpoint()) {
          isFinished = true;
        }

        Logger.recordOutput("AutoAlign/target_tag", targetPose2d);
        Logger.recordOutput("AutoAlign/angle", rotation2d.getRadians());
        Logger.recordOutput("AutoAlign/theta(rad)", rotation2d);

        Logger.recordOutput("AutoAlign/effort_y", yeffort);
        Logger.recordOutput("AutoAlign/effort_x", xeffort);
        Logger.recordOutput("AutoAlign/effort_theta", thetaeffort);

        Logger.recordOutput("AutoAlign/error_x", x.getError());
        Logger.recordOutput("AutoAlign/error_y", y.getError());

        Logger.recordOutput("AutoAlign/robot_pose", robotPose);

        drive.runVelocity(speeds);
      }

      Logger.recordOutput("AutoAlign/targets_valid", targetsValid);
      SmartDashboard.putBoolean("Lineup Valid", targetsValid);
    }

    Logger.recordOutput("AutoAlign/best_id", targetId);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    drive.runVelocity(new ChassisSpeeds());
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return isFinished;
  }
}

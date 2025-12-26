// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.assist.AutoAlign;
import frc.robot.commands.assist.ReefSide;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.AlgaeIntake;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.CoralShooterSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.LED;
import frc.robot.subsystems.drive.*;
import frc.robot.subsystems.vision.*;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final AlgaeIntake m_AlgaeIntake;
  private final ElevatorSubsystem m_Elevator;
  private final CoralShooterSubsystem m_Coral;
  private final ReefscapeCommandFactory m_CommandFactory;
  private final Climber m_Climber;
  private final LED m_Led;
  private final Vision vision;

  // Controllers
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);
  private final CommandXboxController m_towerController =
      new CommandXboxController(OperatorConstants.kTowerControllerPort);

  // Triggers that are not associated with the joystick directly but count on the joystick
  Trigger m_TriggerTowerController_RightTrigger =
      new Trigger(
          () ->
              (m_towerController.getRightTriggerAxis()
                  >= Constants.CoralConstants.CORAL_EJECT_TRIGGER_MINIMUM));
  Trigger m_TriggerDriverController_RightTrigger =
      new Trigger(
          () ->
              (m_driverController.getRightTriggerAxis()
                  >= Constants.ClimberConstants.CLIMBER_TRIGGER_MINIMUM));

  Trigger m_TriggerDriverController_LeftTrigger =
      new Trigger(
          () ->
              (m_driverController.getLeftTriggerAxis()
                  >= Constants.CoralConstants.CORAL_BARGE_TRIGGER_MINIMUM));

  // Dashboard inputs
  private final SendableChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
        this.vision =
            new Vision(
                drive,
                new VisionIOPhotonVision(
                    VisionConstants.camera0Name, VisionConstants.robotToCamera0)
                // new VisionIOPhotonVision( VisionConstants.camera1Name,
                // VisionConstants.robotToCamera1)
                );

        // Sim robot, instantiate physics sim IO implementations

        m_AlgaeIntake = new AlgaeIntake();
        m_Elevator = new ElevatorSubsystem();
        m_Coral = new CoralShooterSubsystem();
        m_Climber = new Climber();
        m_Led = new LED();
        m_CommandFactory =
            new ReefscapeCommandFactory(
                m_Elevator,
                m_Coral,
                m_AlgaeIntake,
                m_Climber,
                m_Led,
                () -> m_towerController.getRightTriggerAxis());

        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        m_AlgaeIntake = new AlgaeIntake();
        m_Elevator = new ElevatorSubsystem();
        m_Coral = new CoralShooterSubsystem();
        m_Climber = new Climber();
        m_Led = new LED();
        m_CommandFactory =
            new ReefscapeCommandFactory(
                m_Elevator,
                m_Coral,
                m_AlgaeIntake,
                m_Climber,
                m_Led,
                () -> m_towerController.getRightTriggerAxis());
        this.vision =
            new Vision(
                drive,
                new VisionIOPhotonVision(
                    VisionConstants.camera0Name, VisionConstants.robotToCamera0)
                );
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        m_AlgaeIntake = new AlgaeIntake();
        m_Elevator = new ElevatorSubsystem();
        m_Coral = new CoralShooterSubsystem();
        m_Climber = new Climber();
        m_Led = new LED();
        m_CommandFactory =
            new ReefscapeCommandFactory(
                m_Elevator,
                m_Coral,
                m_AlgaeIntake,
                m_Climber,
                m_Led,
                () -> m_towerController.getRightTriggerAxis());
        this.vision =
            new Vision(
                drive,
                new VisionIOPhotonVision(
                    VisionConstants.camera0Name, VisionConstants.robotToCamera0));
        break;
    }

    /* Named Commands */
    NamedCommands.registerCommand(
        "reset gyro",
        Commands.runOnce(
                () ->
                    drive.setPose(
                        new Pose2d(
                            drive.getPose().getTranslation(),
                            drive
                                .getGyroIOPigeon2()
                                .getYawRotation2d()
                                .rotateBy(new Rotation2d(Math.PI)))),
                drive)
            .ignoringDisable(true));

    NamedCommands.registerCommand("Score L2", m_CommandFactory.autoReefLevelTwoScore(true));
    NamedCommands.registerCommand("Score L3", m_CommandFactory.autoReefLevelThreeScore(true));
    NamedCommands.registerCommand("Score L4", m_CommandFactory.autoReefLevelFourScore(true));
    NamedCommands.registerCommand("Raise L4", m_CommandFactory.autoReefLevelFourScore(false));
    NamedCommands.registerCommand("PreRaise L4", m_CommandFactory.autoReefLevelFourPreRaise());
    NamedCommands.registerCommand("PreRaise L3", m_CommandFactory.autoReefLevelThreePreRaise());
    NamedCommands.registerCommand("PreRaise L2", m_CommandFactory.autoReefLevelTwoPreRaise());

    NamedCommands.registerCommand(
        "intake from source",
        m_CommandFactory
            .coralIntake(Constants.CoralConstants.CORAL_INTAKE_SPEED)
            .until(() -> m_Coral.getCoralShooterProximitySensor()));

    NamedCommands.registerCommand("Lower Elevator", m_CommandFactory.elevatorStow());

    // Set up auto routines
    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Path Chooser", autoChooser);

    // Configure the button bindings
    configureButtonBindings();
  }


  private void configureButtonBindings() {

    /*
     * ----------TOWER CONTROLS----------
     */

    // Elevator
    m_towerController
        .b()
        .whileTrue(m_CommandFactory.coralIntake(Constants.CoralConstants.CORAL_INTAKE_SPEED));
    m_towerController.a().onTrue(m_CommandFactory.reefLevelTwo());
    m_towerController.x().onTrue(m_CommandFactory.reefLevelThree());
    m_towerController.y().onTrue(m_CommandFactory.reefLevelFour());

    // Algae
    m_towerController
        .rightBumper()
        .whileTrue(
            m_CommandFactory.reefEjectAlgaeLevelTwo(
                Constants.CoralConstants.CORAL_ALGAE_EJECT_SPEED));
    m_towerController
        .leftBumper()
        .whileTrue(
            m_CommandFactory.reefEjectAlgaeLevelThree(
                Constants.CoralConstants.CORAL_ALGAE_EJECT_SPEED));


    /*
     * ----------DRIVER CONTROLS----------
     */

    //Climb - hold right trigger to pop funnel, Y button to secure climber
    m_TriggerDriverController_RightTrigger.whileTrue(
        m_CommandFactory.climbDeepPID(
            () -> m_driverController.y().getAsBoolean(),
            Constants.ClimberConstants.CLIMBER_ROTATIONS_NEW));

    // Barge Score - Left trigger to score position, X button to score
    m_TriggerDriverController_LeftTrigger.whileTrue(
        m_CommandFactory.bargeAlgaeScore(() -> m_driverController.x().getAsBoolean()));

    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -m_driverController.getLeftY(),
            () -> -m_driverController.getLeftX(),
            () -> -m_driverController.getRightX()));

    // Auto alignment quick actions
    m_driverController.leftBumper().whileTrue(new AutoAlign(ReefSide.LEFT, drive, vision));
    m_driverController.rightBumper().whileTrue(new AutoAlign(ReefSide.RIGHT, drive, vision));

    //Reset gyro to 0° when Back button is pressed, used for missalignment correction
    m_driverController
        .back()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), new Rotation2d())),
                    drive)
                .ignoringDisable(true));

    // Reset gyro to 0° + 180°, only used during testing and unique circumstances
    m_driverController
        .start()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(
                                drive.getPose().getTranslation(),
                                drive
                                    .getGyroIOPigeon2()
                                    .getYawRotation2d()
                                    .rotateBy(new Rotation2d(Math.PI)))),
                    drive)
                .ignoringDisable(true));



    /*
    * ---------DEFAULT SUBSYSTEM COMMANDS---------
    */

    m_Led.setDefaultCommand(m_CommandFactory.ledMessages());
    m_AlgaeIntake.setDefaultCommand(m_CommandFactory.algaeStow());
    m_Coral.setDefaultCommand(
        m_CommandFactory.defaultCoralSubsystemCommand(
            Constants.CoralConstants.CORAL_ALGAE_EJECT_HOLD));

    // END DEFAULT SECTION

    
    // TEST ONLY BINDINGS - REMOVE BEFORE TOURNAMENT

    // END TEST ONLY BINDINGS
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }

  // helper routine to enable or disable april tag measurement processing
  public void processAprilTagMeasurements(boolean value) {
    if (drive != null) {
      drive.setAcceptVisionMeasurements(value);
    }
  }
  // helper routine to to get the value that says whether we are going to allow apriltag data
  public boolean getProcessAprilTagMeasurements() {
    return drive.getAcceptVisionMeasurements();
  }
}

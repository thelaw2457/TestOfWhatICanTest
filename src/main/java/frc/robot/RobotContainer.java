// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.ExampleCommand;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.SuperStructure;
import frc.robot.subsystems.SuperStructure.RobotState;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser; 
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;   
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import com.pathplanner.lib.auto.AutoBuilder;

public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();
  private final DriveSubsystem m_driveSubsystem = new DriveSubsystem();
  
  // Initialize SuperStructure and pass in the DriveSubsystem
  private final SuperStructure m_superStructure = new SuperStructure(m_driveSubsystem);

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  // SendableChooser to select auto routines from the dashboard
  private final SendableChooser<Command> m_autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Set up the default field-oriented drive command.
    m_driveSubsystem.setDefaultCommand(
        m_driveSubsystem.run(
            () -> m_driveSubsystem.driveFieldOriented(
                -m_driverController.getLeftY(),  
                -m_driverController.getLeftX(),  
                -m_driverController.getRightX() 
            )
        )
    );

    // CRASH PROTECTION SAFE-GUARD: Only build the chooser if PathPlanner configured successfully
    if (AutoBuilder.isConfigured()) {
        m_autoChooser = AutoBuilder.buildAutoChooser();
    } else {
        // Fallback option to prevent code from crashing if your PathPlanner settings file is missing
        m_autoChooser = new SendableChooser<>();
        m_autoChooser.setDefaultOption("PathPlanner Error! Check Logs", new InstantCommand());
    }
    SmartDashboard.putData("Auto Mode", m_autoChooser);

    // Configure the trigger bindings
    configureBindings();
  }

  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));

    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    m_driverController.b().whileTrue(m_exampleSubsystem.exampleMethodCommand());

    // --- Direct Drivetrain Utility Bindings ---

    // Press A to instantly zero/reset your gyro heading (Crucial for field-oriented drift fix)
    m_driverController.a().onTrue(m_driveSubsystem.runOnce(() -> m_driveSubsystem.zeroHeading()));

    // Press Y to instantly snap the target heading to 0 degrees (Facing straight down-field)
    m_driverController.y().onTrue(m_driveSubsystem.snapToAngleCommand(Rotation2d.fromDegrees(0)));

    // --- SuperStructure State Machine Bindings ---

    // Hold Right Bumper to enter SCORING state (triggers X_BRAKE on drive + scoring mechanisms)
    m_driverController.rightBumper().whileTrue(
        m_superStructure.setStateCommand(RobotState.SCORING)
    );

    // Hold Left Bumper to enter AIMING state (triggers VISION_ALIGNMENT on drive + shooter prep)
    m_driverController.leftBumper().whileTrue(
        m_superStructure.setStateCommand(RobotState.AIMING)
    );

    // Example: Hold Left Trigger for INTAKING state
    m_driverController.leftTrigger().whileTrue(
        m_superStructure.setStateCommand(RobotState.INTAKING)
    );
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // Returns the selected auto path chosen by the drivers on the dashboard
    return m_autoChooser.getSelected();
  }
}
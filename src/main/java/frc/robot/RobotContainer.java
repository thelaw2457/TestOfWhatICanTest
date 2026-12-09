package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.DrivetrainState;

public class RobotContainer {
    public enum RobotState {
        DISABLED,
        TELEOP_DRIVE,
        BRAKE,
        POINT_WHEELS,
        SYSID,
        AUTONOMOUS
    }

    private final double MaxSpeed = 0.9 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private final double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    // Separate auto drive request with no deadband so slow auto speeds aren't zeroed out
    private final SwerveRequest.FieldCentric autoDrive = new SwerveRequest.FieldCentric();
    private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    private final Telemetry logger = new Telemetry(MaxSpeed);
    private final CommandXboxController driverXbox = new CommandXboxController(0);
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    private final SendableChooser<Command> autoChooser;
    private RobotState m_robotState = RobotState.DISABLED;

    public RobotContainer() {
        drivetrain.configureDeadbands(MaxSpeed * 0.1, MaxAngularRate * 0.1);
        drivetrain.setDefaultCommand(drivetrain.runStateMachine());
        NamedCommands.registerCommand("TrackTag11", drivetrain.trackTag11Command());

        configureBindings();

        autoChooser = AutoBuilder.buildAutoChooser();
        autoChooser.setDefaultOption("Drive Forward (5s)", getDriveForwardAuto());
        SmartDashboard.putData("Auto Choices", autoChooser);
    }

    public RobotState getRobotState() {
        return m_robotState;
    }

    private void transitionTo(RobotState nextState) {
        if (m_robotState == nextState) {
            return;
        }
        m_robotState = nextState;

        switch (nextState) {
            case DISABLED -> drivetrain.requestState(DrivetrainState.IDLE);
            case TELEOP_DRIVE -> drivetrain.requestState(DrivetrainState.FIELD_CENTRIC);
            case BRAKE -> drivetrain.requestState(DrivetrainState.BRAKE);
            case POINT_WHEELS -> drivetrain.requestState(DrivetrainState.POINT_WHEELS);
            case SYSID, AUTONOMOUS -> {
                // Controlled directly by the active SysId or Autonomous command
            }
        }
    }

    private void configureBindings() {
        // Mode-level state transitions
        RobotModeTriggers.disabled().onTrue(
            Commands.runOnce(() -> transitionTo(RobotState.DISABLED), drivetrain)
                .ignoringDisable(true)
        );

        RobotModeTriggers.teleop().onTrue(
            Commands.runOnce(() -> transitionTo(RobotState.TELEOP_DRIVE), drivetrain)
        );

        RobotModeTriggers.autonomous().onTrue(
            Commands.runOnce(() -> transitionTo(RobotState.AUTONOMOUS))
        );

        // Continuously read driver sticks and update teleop state
        Commands.run(() -> {
            double leftX = -driverXbox.getLeftX();
            double leftY = -driverXbox.getLeftY();
            double rightX = -driverXbox.getRightX();

            drivetrain.setDesiredFieldSpeeds(
                leftY * MaxSpeed,
                leftX * MaxSpeed,
                rightX * MaxAngularRate
            );

            // Only update wheel angle if stick is pushed outside deadband to avoid Rotation2d(0, 0) error
            if (Math.hypot(leftY, leftX) > 0.1) {
                drivetrain.setDesiredWheelDirection(new Rotation2d(leftY, leftX));
            }

            if (DriverStation.isDisabled()) {
                transitionTo(RobotState.DISABLED);
            } else if (DriverStation.isTeleop() && m_robotState != RobotState.SYSID) {
                if (driverXbox.y().getAsBoolean() && !driverXbox.back().getAsBoolean() && !driverXbox.start().getAsBoolean()) {
                    transitionTo(RobotState.BRAKE);
                } else if (driverXbox.b().getAsBoolean()) {
                    transitionTo(RobotState.POINT_WHEELS);
                } else {
                    transitionTo(RobotState.TELEOP_DRIVE);
                }
            }
        }).ignoringDisable(true).schedule();

        // SysId state bindings
        driverXbox.back().and(driverXbox.y()).whileTrue(
            runSysIdState(DrivetrainState.SYSID_DYNAMIC_FORWARD, drivetrain.sysIdDynamic(Direction.kForward))
        );
        driverXbox.back().and(driverXbox.x()).whileTrue(
            runSysIdState(DrivetrainState.SYSID_DYNAMIC_REVERSE, drivetrain.sysIdDynamic(Direction.kReverse))
        );
        driverXbox.start().and(driverXbox.y()).whileTrue(
            runSysIdState(DrivetrainState.SYSID_QUASISTATIC_FORWARD, drivetrain.sysIdQuasistatic(Direction.kForward))
        );
        driverXbox.start().and(driverXbox.x()).whileTrue(
            runSysIdState(DrivetrainState.SYSID_QUASISTATIC_REVERSE, drivetrain.sysIdQuasistatic(Direction.kReverse))
        );

        // Reset field-centric heading
        driverXbox.a().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
        // snap to face el taggo 11
        driverXbox.leftBumper().whileTrue(drivetrain.trackTag11Command());

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    private Command runSysIdState(DrivetrainState sysIdState, Command sysIdCommand) {
        return Commands.sequence(
            Commands.runOnce(() -> {
                m_robotState = RobotState.SYSID;
                drivetrain.requestState(sysIdState);
            }),
            sysIdCommand
        ).finallyDo(() -> transitionTo(DriverStation.isTeleop() ? RobotState.TELEOP_DRIVE : RobotState.DISABLED));
    }

    private Command getDriveForwardAuto() {
        return Commands.sequence(
            Commands.runOnce(() -> transitionTo(RobotState.AUTONOMOUS)),
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            drivetrain.applyRequest(() ->
                autoDrive.withVelocityX(1.0)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            ).withTimeout(5.0),
            drivetrain.applyRequest(() -> idle)
        ).finallyDo(() -> transitionTo(DriverStation.isTeleop() ? RobotState.TELEOP_DRIVE : RobotState.DISABLED));
    }

    public Command getAutonomousCommand() {
        Command selected = autoChooser.getSelected();
        if (selected == null) {
            return Commands.none();
        }
        return Commands.sequence(
            Commands.runOnce(() -> transitionTo(RobotState.AUTONOMOUS)),
            selected
        ).finallyDo(() -> transitionTo(DriverStation.isTeleop() ? RobotState.TELEOP_DRIVE : RobotState.DISABLED));
    }
}
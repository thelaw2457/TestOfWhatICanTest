package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.DriveSubsystem.DriveState;

public class SuperStructure extends SubsystemBase {

    // Define high-level robot goals
    public enum RobotState {
        IDLE,               // Normal driving, mechanisms stowed
        INTAKING,           // Lower intake, normal driving
        AIMING,             // Lock onto vision target, spin up shooter
        SCORING,            // Lock wheels (X-Brake) and release game piece
        CLIMBING            // Slow drive / lock heading for endgame
    }

    private RobotState m_currentState = RobotState.IDLE;

    // References to the subsystems SuperStructure coordinates
    private final DriveSubsystem m_drive;
    // Add your other subsystems here as you build them:
    // private final ElevatorSubsystem m_elevator;
    // private final IntakeSubsystem m_intake;

    public SuperStructure(DriveSubsystem drive /*, ElevatorSubsystem elevator, IntakeSubsystem intake */) {
        this.m_drive = drive;
        // this.m_elevator = elevator;
        // this.m_intake = intake;
    }

    public void setRobotState(RobotState newState) {
        this.m_currentState = newState;
    }

    public RobotState getRobotState() {
        return m_currentState;
    }

    @Override
    public void periodic() {
        // Coordinate subsystem states based on the high-level RobotState
        switch (m_currentState) {
            case IDLE:
                // Only revert to FIELD_ORIENTED if PathPlanner isn't actively driving
                if (m_drive.getCurrentCommand() == null) {
                    m_drive.setState(DriveState.FIELD_ORIENTED);
                }
                // m_intake.stow();
                // m_elevator.goToBottom();
                break;

            case INTAKING:
                m_drive.setState(DriveState.FIELD_ORIENTED);
                // m_intake.deployAndRun();
                break;

            case AIMING:
                // Automatically hands control of rotation over to Limelight in DriveSubsystem
                m_drive.setState(DriveState.VISION_ALIGNMENT);
                // m_elevator.goToScoringHeight();
                break;

            case SCORING:
                // Locks the swerve modules in an X so defense can't push you off target
                m_drive.setState(DriveState.X_BRAKE);
                // if (isReadyToScore()) { m_intake.eject(); }
                break;

            case CLIMBING:
                // Snap robot straight ahead (0 degrees) for easier alignment
                m_drive.setSnapToAngle(Rotation2d.fromDegrees(0));
                break;
        }

        SmartDashboard.putString("SuperStructure State", m_currentState.toString());
    }

    // --- COMMAND FACTORIES FOR ROBOTCONTAINER & PATHPLANNER ---

    /**
     * Transitions to a state while held, then automatically returns to IDLE when released.
     */
    public Command setStateCommand(RobotState targetState) {
        return this.run(() -> setRobotState(targetState))
                   .finallyDo(() -> setRobotState(RobotState.IDLE));
    }

    /**
     * One-shot state change (great for PathPlanner NamedCommands in auto).
     */
    public Command setStateInstantCommand(RobotState targetState) {
        return this.runOnce(() -> setRobotState(targetState));
    }
}
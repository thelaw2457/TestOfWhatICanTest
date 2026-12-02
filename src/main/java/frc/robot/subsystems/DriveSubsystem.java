package frc.robot.subsystems;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

// PathPlanner Imports
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

public class DriveSubsystem extends SubsystemBase {

    public enum DriveState {
        FIELD_ORIENTED,
        VISION_ALIGNMENT,
        X_BRAKE,
        PATHPLANNER
    }

    // 1. PHYSICAL MAX SPEED LIMITERS FOR JOYSTICK SCALING
    public static final double kMaxSpeedMetersPerSecond = 4.5; 
    public static final double kMaxAngularSpeedRadiansPerSecond = 2 * Math.PI; 

    private DriveState m_currentState = DriveState.FIELD_ORIENTED;
    private ChassisSpeeds m_manualSpeeds = new ChassisSpeeds();
    private ChassisSpeeds m_pathplannerSpeeds = new ChassisSpeeds();

    private final PIDController m_headingPID = new PIDController(4.0, 0.0, 0.1); 
    private Rotation2d m_targetHeading = new Rotation2d();
    private boolean m_isHeadingLocked = false;

    // Wheelbase configuration (24" x 24")
    private final Translation2d m_frontLeftLocation = new Translation2d(0.305, 0.305);
    private final Translation2d m_frontRightLocation = new Translation2d(0.305, -0.305);
    private final Translation2d m_backLeftLocation = new Translation2d(-0.305, 0.305);
    private final Translation2d m_backRightLocation = new Translation2d(-0.305, -0.305);

    private final SwerveDriveKinematics m_kinematics = new SwerveDriveKinematics(
        m_frontLeftLocation, m_frontRightLocation, m_backLeftLocation, m_backRightLocation
    );

    // Simulated / Real Odometry States Tracking
    private Rotation2d m_simGyroHeading = new Rotation2d();
    private final SwerveModulePosition[] m_modulePositions = new SwerveModulePosition[] {
        new SwerveModulePosition(0, new Rotation2d()),
        new SwerveModulePosition(0, new Rotation2d()),
        new SwerveModulePosition(0, new Rotation2d()),
        new SwerveModulePosition(0, new Rotation2d())
    };

    private final SwerveDrivePoseEstimator m_poseEstimator = new SwerveDrivePoseEstimator(
        m_kinematics, 
        new Rotation2d(), 
        m_modulePositions, 
        new Pose2d()
    );

    // The Field2d widget handles the dashboard stream!
    private final Field2d m_field = new Field2d();

    public DriveSubsystem() {
        m_headingPID.enableContinuousInput(-Math.PI, Math.PI);
        SmartDashboard.putData("Field", m_field);

        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                this::getPose,                       
                this::resetPose,                     
                this::getRobotRelativeSpeeds,        
                this::driveRobotRelativeFromPath,    
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0), 
                    new PIDConstants(4.5, 0.0, 0.0)  
                ),
                config,                              
                () -> {
                    var alliance = DriverStation.getAlliance();
                    return alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;
                },
                this                                 
            );
        } catch (Exception e) {
            DriverStation.reportError("Failed to load PathPlanner: " + e.getMessage(), e.getStackTrace());
        }
    }

    public Pose2d getPose() { 
        return m_poseEstimator.getEstimatedPosition(); 
    }

    public void resetPose(Pose2d pose) {
        m_poseEstimator.resetPosition(getHeading(), m_modulePositions, pose);
    }

    public Rotation2d getHeading() { 
        if (RobotBase.isSimulation()) {
            return m_simGyroHeading;
        }
        return new Rotation2d(); // Replace with your real gyro object (e.g., m_pigeon.getRotation2d())
    }

    public ChassisSpeeds getRobotRelativeSpeeds() {
        return m_kinematics.toChassisSpeeds(
            new SwerveModuleState(0, m_modulePositions[0].angle),
            new SwerveModuleState(0, m_modulePositions[1].angle),
            new SwerveModuleState(0, m_modulePositions[2].angle),
            new SwerveModuleState(0, m_modulePositions[3].angle)
        );
    }

    public void zeroHeading() {
        m_simGyroHeading = new Rotation2d();
        resetPose(new Pose2d(getPose().getTranslation(), new Rotation2d()));
    }

    private void driveRobotRelativeFromPath(ChassisSpeeds robotRelativeSpeeds) {
        this.m_currentState = DriveState.PATHPLANNER;
        this.m_pathplannerSpeeds = robotRelativeSpeeds;
    }

    public void driveFieldOriented(double xSpeedInput, double ySpeedInput, double rotSpeedInput) {
        // 2. SCALE CONTROLLER PERCENTAGES TO METRIC SPEEDS FOR MOTION
        double xSpeed = xSpeedInput * kMaxSpeedMetersPerSecond;
        double ySpeed = ySpeedInput * kMaxSpeedMetersPerSecond;
        double rotSpeed = rotSpeedInput * kMaxAngularSpeedRadiansPerSecond;

        if (Math.abs(rotSpeedInput) > 0.05) {
            m_isHeadingLocked = false;
        } else if (!m_isHeadingLocked) {
            m_targetHeading = getHeading();
            m_isHeadingLocked = true;
            m_headingPID.reset();
        }

        double finalRotSpeed = rotSpeed;
        if (m_isHeadingLocked) {
            finalRotSpeed = m_headingPID.calculate(getHeading().getRadians(), m_targetHeading.getRadians());
        }

        this.m_manualSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, finalRotSpeed, getHeading());
    }

    public void setSnapToAngle(Rotation2d angle) {
        this.m_targetHeading = angle;
        this.m_isHeadingLocked = true;
    }

    public void setState(DriveState newState) {
        this.m_currentState = newState;
    }

    @Override
    public void periodic() {
        SwerveModuleState[] moduleStates;

        switch (m_currentState) {
            case FIELD_ORIENTED:
                moduleStates = m_kinematics.toSwerveModuleStates(m_manualSpeeds);
                break;
            case PATHPLANNER:
                moduleStates = m_kinematics.toSwerveModuleStates(m_pathplannerSpeeds);
                break;
            case VISION_ALIGNMENT:
                double tx = SmartDashboard.getNumber("LimelightX", 0.0);
                double rotOutput = tx * 0.05;
                moduleStates = m_kinematics.toSwerveModuleStates(new ChassisSpeeds(0.0, 0.0, rotOutput));
                break;
            case X_BRAKE:
                moduleStates = new SwerveModuleState[] {
                    new SwerveModuleState(0, Rotation2d.fromDegrees(45)),
                    new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
                    new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
                    new SwerveModuleState(0, Rotation2d.fromDegrees(45))
                };
                break;
            default:
                moduleStates = m_kinematics.toSwerveModuleStates(new ChassisSpeeds());
                break;
        }

        // --- SIMULATION PHYSICS EMULATION LOOP ---
        if (RobotBase.isSimulation()) {
            ChassisSpeeds relativeSpeeds = m_kinematics.toChassisSpeeds(moduleStates);
            m_simGyroHeading = m_simGyroHeading.plus(new Rotation2d(relativeSpeeds.omegaRadiansPerSecond * 0.020));
            
            for (int i = 0; i < 4; i++) {
                m_modulePositions[i] = new SwerveModulePosition(
                    m_modulePositions[i].distanceMeters + (moduleStates[i].speedMetersPerSecond * 0.020),
                    moduleStates[i].angle
                );
            }
        } else {
            // Hardware updates go here: e.g., m_frontLeftModule.set(moduleStates[0]);
        }

        // Keep position math synchronized
        m_poseEstimator.update(getHeading(), m_modulePositions);
        m_field.setRobotPose(getPose());
        
        SmartDashboard.putString("Swerve State", m_currentState.toString());

        if (m_currentState == DriveState.PATHPLANNER) {
            m_currentState = DriveState.FIELD_ORIENTED;
        }
    }

    // --- TRANSITION COMMAND FACTORIES ---

    public Command snapToAngleCommand(Rotation2d angle) {
        return this.run(() -> setSnapToAngle(angle));
    }

    public Command xBrakeCommand() {
        return this.run(() -> setState(DriveState.X_BRAKE))
                   .finallyDo(() -> setState(DriveState.FIELD_ORIENTED));
    }

    public Command visionAlignCommand() {
        return this.run(() -> setState(DriveState.VISION_ALIGNMENT))
                   .finallyDo(() -> setState(DriveState.FIELD_ORIENTED));
    }
}

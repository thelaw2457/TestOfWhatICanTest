package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import java.util.Optional;
import java.util.function.Supplier;
//vision
import edu.wpi.first.math.VecBuilder;
import frc.robot.LimelightHelpers;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;

public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
    private static final String LEFT_LL = "limelight-left";
    private static final String RIGHT_LL = "limelight-right";
    private static final double kSimLoopPeriod = 0.004; // 4 ms
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;

    /* Blue alliance sees forward as 0 degrees (toward red alliance wall) */
    private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.kZero;
    /* Red alliance sees forward as 180 degrees (toward blue alliance wall) */
    private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;
    /* Keep track if we've ever applied the operator perspective before or not */
    private boolean m_hasAppliedOperatorPerspective = false;

    /* State machine fields */
    private DrivetrainState m_state = DrivetrainState.IDLE;
    private double m_desiredVx = 0.0;
    private double m_desiredVy = 0.0;
    private double m_desiredOmega = 0.0;
    private Rotation2d m_desiredWheelAngle = Rotation2d.kZero;
    private double m_deadband = 0.0;
    private double m_rotationalDeadband = 0.0;

    /* Reusable SwerveRequests */
    private final SwerveRequest.Idle m_idleRequest = new SwerveRequest.Idle();
    private final SwerveRequest.FieldCentric m_fieldCentricRequest = new SwerveRequest.FieldCentric()
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake m_brakeRequest = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt m_pointRequest = new SwerveRequest.PointWheelsAt();
    private final SwerveRequest.ApplyRobotSpeeds m_pathApplyRobotSpeeds =
        new SwerveRequest.ApplyRobotSpeeds();

    /* Swerve requests to apply during SysId characterization */
    private final SwerveRequest.SysIdSwerveTranslation m_translationCharacterization = new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains m_steerCharacterization = new SwerveRequest.SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveRotation m_rotationCharacterization = new SwerveRequest.SysIdSwerveRotation();

    private final SysIdRoutine m_sysIdRoutineTranslation = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            Volts.of(4),
            null,
            state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            output -> setControl(m_translationCharacterization.withVolts(output)),
            null,
            this
        )
    );

    private final SysIdRoutine m_sysIdRoutineSteer = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            Volts.of(7),
            null,
            state -> SignalLogger.writeString("SysIdSteer_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            volts -> setControl(m_steerCharacterization.withVolts(volts)),
            null,
            this
        )
    );

    private final SysIdRoutine m_sysIdRoutineRotation = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(Math.PI / 6).per(Second),
            Volts.of(Math.PI),
            null,
            state -> SignalLogger.writeString("SysIdRotation_State", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            output -> {
                setControl(m_rotationCharacterization.withRotationalRate(output.in(Volts)));
                SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
            },
            null,
            this
        )
    );

    private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineTranslation;

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, modules);
        configurePathPlanner();
        if (Utils.isSimulation()) {
            startSimThread();
        }
    }

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, odometryUpdateFrequency, modules);
        configurePathPlanner();
        if (Utils.isSimulation()) {
            startSimThread();
        }
    }

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        Matrix<N3, N1> odometryStandardDeviation,
        Matrix<N3, N1> visionStandardDeviation,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, odometryUpdateFrequency, odometryStandardDeviation, visionStandardDeviation, modules);
        configurePathPlanner();
        if (Utils.isSimulation()) {
            startSimThread();
        }
    }

    public void configureDeadbands(double translationDeadband, double rotationalDeadband) {
        m_deadband = translationDeadband;
        m_rotationalDeadband = rotationalDeadband;
        m_fieldCentricRequest
            .withDeadband(m_deadband)
            .withRotationalDeadband(m_rotationalDeadband);
    }

    public DrivetrainState getDrivetrainState() {
        return m_state;
    }

    public void requestState(DrivetrainState nextState) {
        if (DriverStation.isDisabled()) {
            m_state = DrivetrainState.IDLE;
            return;
        }
        m_state = nextState;
    }

    public void setDesiredFieldSpeeds(double vxMetersPerSec, double vyMetersPerSec, double omegaRadPerSec) {
        m_desiredVx = vxMetersPerSec;
        m_desiredVy = vyMetersPerSec;
        m_desiredOmega = omegaRadPerSec;
    }

    public void setDesiredWheelDirection(Rotation2d direction) {
        m_desiredWheelAngle = direction;
    }

    public Command runStateMachine() {
        return run(() -> {
            if (DriverStation.isDisabled()) {
                m_state = DrivetrainState.IDLE;
            }

            switch (m_state) {
                case IDLE -> setControl(m_idleRequest);
                case FIELD_CENTRIC -> setControl(
                    m_fieldCentricRequest
                        .withVelocityX(m_desiredVx)
                        .withVelocityY(m_desiredVy)
                        .withRotationalRate(m_desiredOmega)
                );
                case BRAKE -> setControl(m_brakeRequest);
                case POINT_WHEELS -> setControl(
                    m_pointRequest.withModuleDirection(m_desiredWheelAngle)
                );
                case SYSID_DYNAMIC_FORWARD,
                     SYSID_DYNAMIC_REVERSE,
                     SYSID_QUASISTATIC_FORWARD,
                     SYSID_QUASISTATIC_REVERSE -> {
                    // Handled by the active SysIdRoutine command
                }
            }
        }).ignoringDisable(true);
    }

    private void configurePathPlanner() {
        try {
            RobotConfig config = RobotConfig.fromGUISettings();

            AutoBuilder.configure(
                () -> getState().Pose,
                this::resetPose,
                () -> getState().Speeds,
                (speeds, feedforwards) -> setControl(
                    m_pathApplyRobotSpeeds
                        .withSpeeds(speeds)
                        .withWheelForceFeedforwardsX(feedforwards.robotRelativeForcesXNewtons())
                        .withWheelForceFeedforwardsY(feedforwards.robotRelativeForcesYNewtons())
                ),
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0),
                    new PIDConstants(5.0, 0.0, 0.0)
                ),
                config,
                () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
                this
            );
        } catch (Exception ex) {
            DriverStation.reportError("Failed to load PathPlanner config: " + ex.getMessage(), ex.getStackTrace());
        }
    }

    public Command applyRequest(Supplier<SwerveRequest> request) {
        return run(() -> this.setControl(request.get()));
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.dynamic(direction);
    }

    @Override
    public void periodic() {
        if (!m_hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
            DriverStation.getAlliance().ifPresent(allianceColor -> {
                setOperatorPerspectiveForward(
                    allianceColor == Alliance.Red
                        ? kRedAlliancePerspectiveRotation
                        : kBlueAlliancePerspectiveRotation
                );
                m_hasAppliedOperatorPerspective = true;
            });
        }
    }

    private void updateLimelightVision(){
        // use CTRE's current field reletave heading , maintained by the pigeon 
        double yaw = getState().Pose.getRotation().getDegrees();
        //send heading to both limelights for megatag 2
        LimelightHelpers.SetRobotOrientation(LEFT_LL, yaw, 0, 0, 0, 0, 0);
        LimelightHelpers.SetRobotOrientation(RIGHT_LL, yaw, 0,0,0,0,0);
         LimelightHelpers.PoseEstimate left = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(LEFT_LL);
        LimelightHelpers.PoseEstimate right = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(RIGHT_LL);
        addVisionEstimate(left, true);
        addVisionEstimate(right, false);





        
    }
    private void addVisionEstimate(LimelightHelpers.PoseEstimate estimate, boolean frontCamera) {
        if (estimate == null) return;
        // only accept megatag 2 estimates
        if (estimate.isMegaTag2) return;
        // must see at least 1 apriltag
        if (estimate.tagCount < 1) return;
        // reject excessively distant tags
        if (estimate.avgTagDistance > 6.0) return;
        //reject invalid measurements
        if(!
        Double.isFinite(estimate.timestampSeconds);
        ||! 
        Double.isFinite(estimate.avgTagDist)
        ||! 
        Double.isFinite(estimate.pose.getX())
        ||!
        Double.isFinite(estimate.pose.getY())){
            return;
        }
        //prevent adding the same camera frame repeatedly
        if (frontCamera){if( estimate.timestampSeconds <= lastFrontTimestamp) return; 
            lastFrontTimestamp = estimate.timestampSeconds;}
        else{if (estimate.timestampSeconds <= lastRearTimestamp) return; 
            lastRearTimestamp = estimate.timestampSeconds;
        }

        //calculate vision uncertainty
        double xyStdDev = .1 + .02 * estimate.avgTagDist * estimate.avgTagDist / estimate.tagCount;
         // 0.1 m + 2 cm per meter of distance
         //megatag 2 relies on gyro heading. dont let vision override the pigeeon heading
        addVisionMeasurement(estimate.pose, estimate.timestampSeconds, VecBuilder.fill(xyStdDev, xyStdDev, 9999999.0));
    }
        Pose2d visionPose = new Pose2d(
            estimate.position.getX(),
            estimate.position.getY(),
            Rotation2d.fromDegrees(estimate.rotation.getZ())
        );

        double timestampSeconds = Utils.currentTimeSeconds() - estimate.latency_millis / 1000.0;

        // Use different standard deviations for left and right limelights
        Matrix<N3, N1> visionStdDevs = isLeft
            ? VecBuilder.fill(0.05, 0.05, Math.toRadians(2.0)) // Left limelight std devs
            : VecBuilder.fill(0.1, 0.1, Math.toRadians(5.0));   // Right limelight std devs

        addVisionMeasurement(visionPose, timestampSeconds, visionStdDevs);
    }

    private void startSimThread() {
        m_lastSimTime = Utils.getCurrentTimeSeconds();

        m_simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - m_lastSimTime;
            m_lastSimTime = currentTime;

            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        m_simNotifier.startPeriodic(kSimLoopPeriod);
    }

    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds));
    }

    @Override
    public void addVisionMeasurement(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs
    ) {
        super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds), visionMeasurementStdDevs);
    }

    @Override
    public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
        return super.samplePoseAt(Utils.fpgaToCurrentTime(timestampSeconds));
    }
}
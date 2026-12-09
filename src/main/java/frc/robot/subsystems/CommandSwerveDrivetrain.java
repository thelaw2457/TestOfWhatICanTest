package frc.robot.subsystems;

import static edu.wpi.first.units.Units.*;

import java.util.Optional;
import java.util.function.Supplier;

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

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import frc.robot.LimelightHelpers;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;

public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
    private static final String LEFT_LL = "limelight-left";
    private static final String RIGHT_LL = "limelight-right";
    private static final int kTargetTagId = 11;
    private static final double kTagSearchOmegaRadPerSec = 1.0;

    /* Target heading used to pick search direction: 0 deg -> turns right (-1), 180 deg -> turns left (+1) */
    private static final Rotation2d kTag11SearchHeading = Rotation2d.fromDegrees(-90.0);

    private double lastLeftTimestamp = -1.0;
    private double lastRightTimestamp = -1.0;
    private static final double kSimLoopPeriod = 0.004; // 4 ms
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;
    private final Field2d m_field = new Field2d();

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

    /* +1.0 = turning left (CCW), -1.0 = turning right (CW) */
    private double m_searchTurnDirection = -1.0;

    /* Closed-loop controller used both in Teleop and as PathPlanner rotation override in Auto */
    private final PIDController m_tagHeadingPid = new PIDController(6.0, 0.0, 0.15);

    /* Reusable SwerveRequests */
    private final SwerveRequest.Idle m_idleRequest = new SwerveRequest.Idle();
    private final SwerveRequest.FieldCentric m_fieldCentricRequest = new SwerveRequest.FieldCentric()
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.FieldCentricFacingAngle m_facingAngleRequest =
        new SwerveRequest.FieldCentricFacingAngle()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.BlueAlliance);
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
        configureHeadingController();
        configurePathPlanner();
        SmartDashboard.putData("Field", m_field);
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
        configureHeadingController();
        configurePathPlanner();
        SmartDashboard.putData("Field", m_field);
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
        configureHeadingController();
        configurePathPlanner();
        SmartDashboard.putData("Field", m_field);
        if (Utils.isSimulation()) {
            startSimThread();
        }
    }

    private void configureHeadingController() {
        m_facingAngleRequest.HeadingController.setPID(6.0, 0.0, 0.15);
        m_facingAngleRequest.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

        m_tagHeadingPid.enableContinuousInput(-Math.PI, Math.PI);
    }

    public void configureDeadbands(double translationDeadband, double rotationalDeadband) {
        m_deadband = translationDeadband;
        m_rotationalDeadband = rotationalDeadband;
        m_fieldCentricRequest
            .withDeadband(m_deadband)
            .withRotationalDeadband(m_rotationalDeadband);
        m_facingAngleRequest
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
        if (nextState == DrivetrainState.ALIGN_TAG_11 && m_state != DrivetrainState.ALIGN_TAG_11) {
            m_searchTurnDirection = computeTurnDirectionFromHeading();
            m_tagHeadingPid.reset();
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
            } else if (DriverStation.isAutonomousEnabled() && m_state != DrivetrainState.ALIGN_TAG_11) {
                m_state = DrivetrainState.AUTO;
            }

            switch (m_state) {
                case IDLE -> setControl(m_idleRequest);
                case AUTO -> {
                    // Handled by PathPlanner AutoBuilder
                }
                case FIELD_CENTRIC -> setControl(
                    m_fieldCentricRequest
                        .withVelocityX(m_desiredVx)
                        .withVelocityY(m_desiredVy)
                        .withRotationalRate(m_desiredOmega)
                );
                case ALIGN_TAG_11 -> {
                    // In Auto while PathPlanner is actively driving a path, PathPlanner applies
                    // computeTag11OmegaRadPerSec() via overrideRotationFeedback.
                    // In Teleop (or stationary in Auto), apply translation + Tag 11 centering directly.
                    if (!DriverStation.isAutonomousEnabled() || getCurrentCommand() == this.getDefaultCommand()) {
                        double omega = computeTag11OmegaRadPerSec();
                        setControl(
                            m_fieldCentricRequest
                                .withVelocityX(m_desiredVx)
                                .withVelocityY(m_desiredVy)
                                .withRotationalRate(omega)
                        );
                    }
                }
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

    /**
     * Computes rotational velocity (rad/s):
     * 1. Until BOTH cameras see Tag 11, rotates in the direction chosen from heading
     *    (0 deg -> right / -1.0, 180 deg -> left / +1.0).
     * 2. Once BOTH cameras see Tag 11, holds Tag 11 centered between both cameras
     *    (leftTx + rightTx = 0) while strafing or driving a path.
     */
    private double computeTag11OmegaRadPerSec() {
        Optional<Double> leftTx = getTagTxDegrees(LEFT_LL, kTargetTagId);
        Optional<Double> rightTx = getTagTxDegrees(RIGHT_LL, kTargetTagId);

        if (leftTx.isPresent() && rightTx.isPresent()) {
            // Both cameras see Tag 11: average tx is 0 deg when Tag 11 is centered between both cameras
            double avgTxDeg = 0.5 * (leftTx.get() + rightTx.get());
            Rotation2d currentHeading = getState().Pose.getRotation();
            Rotation2d targetHeading = currentHeading.minus(Rotation2d.fromDegrees(avgTxDeg));
            return m_tagHeadingPid.calculate(currentHeading.getRadians(), targetHeading.getRadians());
        }

        // Keep turning in the heading-selected direction (0 deg -> right, 180 deg -> left)
        // until BOTH cameras see Tag 11
        return m_searchTurnDirection * kTagSearchOmegaRadPerSec;
    }

    private void updateLimelightVision() {
        double yaw = getState().Pose.getRotation().getDegrees();
        LimelightHelpers.SetRobotOrientation(LEFT_LL, yaw, 0, 0, 0, 0, 0);
        LimelightHelpers.SetRobotOrientation(RIGHT_LL, yaw, 0, 0, 0, 0, 0);

        LimelightHelpers.PoseEstimate left = LimelightHelpers.getBotPoseEstimate_wpiBlue(LEFT_LL);
        LimelightHelpers.PoseEstimate right = LimelightHelpers.getBotPoseEstimate_wpiBlue(RIGHT_LL);
        addVisionEstimate(left, true);
        addVisionEstimate(right, false);
    }

    private void addVisionEstimate(LimelightHelpers.PoseEstimate estimate, boolean leftCamera) {
        if (estimate == null) return;
        if (!estimate.isMegaTag2) return;
        if (estimate.tagCount < 1) return;
        if (estimate.avgTagDist > 6.0) return;
        if (!Double.isFinite(estimate.timestampSeconds)) return;
        if (!Double.isFinite(estimate.avgTagDist)) return;
        if (!Double.isFinite(estimate.pose.getX())) return;
        if (!Double.isFinite(estimate.pose.getY())) return;

        if (leftCamera) {
            if (estimate.timestampSeconds <= lastLeftTimestamp) return;
            lastLeftTimestamp = estimate.timestampSeconds;
        } else {
            if (estimate.timestampSeconds <= lastRightTimestamp) return;
            lastRightTimestamp = estimate.timestampSeconds;
        }

        double stdDevX = 0.15 + 0.05 * estimate.avgTagDist * estimate.avgTagDist / estimate.tagCount;
        double stdDevTheta = estimate.tagCount >= 2 ? Math.toRadians(30.0) : 9999999.0;

        addVisionMeasurement(
            estimate.pose,
            estimate.timestampSeconds,
            VecBuilder.fill(stdDevX, stdDevX, stdDevTheta)
        );
    }

    private boolean cameraSeesTag(String limelightName, int tagId) {
        return getTagTxDegrees(limelightName, tagId).isPresent();
    }

    /**
     * Returns the horizontal offset (tx in degrees) to the requested tag ID if visible on that Limelight.
     */
    private Optional<Double> getTagTxDegrees(String limelightName, int tagId) {
        if (!LimelightHelpers.getTV(limelightName)) {
            return Optional.empty();
        }
        if ((int) LimelightHelpers.getFiducialID(limelightName) == tagId) {
            return Optional.of(LimelightHelpers.getTX(limelightName));
        }
        for (LimelightHelpers.RawFiducial fiducial : LimelightHelpers.getRawFiducials(limelightName)) {
            if (fiducial.id == tagId) {
                return Optional.of(fiducial.txnc);
            }
        }
        return Optional.empty();
    }

    /**
     * Always chooses turn direction from the robot's current heading:
     * - Heading near 0 deg   -> returns -1.0 (turn right / CW)
     * - Heading near 180 deg -> returns +1.0 (turn left / CCW)
     */
    private double computeTurnDirectionFromHeading() {
        Rotation2d currentHeading = getState().Pose.getRotation();
        double headingErrorRad = MathUtil.angleModulus(
            kTag11SearchHeading.minus(currentHeading).getRadians()
        );

        return headingErrorRad >= 0.0 ? 1.0 : -1.0;
    }

    /**
     * Works in BOTH Auto and Teleop:
     * - When started, checks heading (0 deg -> turns right, 180 deg -> turns left) until both cameras see Tag 11.
     * - Once both cameras see Tag 11, keeps Tag 11 centered between both cameras while strafing or running Auto paths.
     */
    public Command trackTag11Command() {
        return Commands.startEnd(
            () -> {
                requestState(DrivetrainState.ALIGN_TAG_11);
                PPHolonomicDriveController.overrideRotationFeedback(this::computeTag11OmegaRadPerSec);
            },
            () -> {
                PPHolonomicDriveController.clearRotationFeedbackOverride();
                requestState(
                    DriverStation.isAutonomousEnabled()
                        ? DrivetrainState.AUTO
                        : DrivetrainState.FIELD_CENTRIC
                );
            }
        ).withName("TrackTag11");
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
        updateLimelightVision();
        m_field.setRobotPose(getState().Pose);

        SmartDashboard.putString("Drive/State", m_state.name());
        SmartDashboard.putNumber("Drive/HeadingDeg", getState().Pose.getRotation().getDegrees());
        SmartDashboard.putString("Tag11/TurnDir", m_searchTurnDirection >= 0 ? "LEFT (CCW)" : "RIGHT (CW)");
        SmartDashboard.putBoolean("Tag11/LeftSees", cameraSeesTag(LEFT_LL, kTargetTagId));
        SmartDashboard.putBoolean("Tag11/RightSees", cameraSeesTag(RIGHT_LL, kTargetTagId));
        SmartDashboard.putBoolean(
            "Tag11/CenteredBoth",
            cameraSeesTag(LEFT_LL, kTargetTagId) && cameraSeesTag(RIGHT_LL, kTargetTagId)
        );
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
package opMode;

import Commands.LimelightTurretTrackCommand;
import Subsystems.LimelightSubsystem;
import Subsystems.TurretShooterSubsystem;
import Subsystems.VisionSubsystem.Alliance;
import util.BallisticsCalculator;

/**
 * LimelightVisionTeleOp — Base TeleOp class utilizing Limelight 3A for vision aiming.
 */
public abstract class LimelightVisionTeleOp extends VisionTeleOp {

    protected LimelightSubsystem limelightSubsystem;

    public LimelightVisionTeleOp(Alliance alliance) {
        super(alliance);
    }

    @Override
    public void initialize() {
        limelightSubsystem = new LimelightSubsystem(hardwareMap, telemetry);
        super.initialize();
        register(limelightSubsystem);
    }

    @Override
    protected void configureDefaultCommands() {
        super.configureDefaultCommands();
        if (limelightSubsystem != null && turretSubsystem != null) {
            turretSubsystem.setDefaultCommand(new LimelightTurretTrackCommand(
                    turretSubsystem,
                    limelightSubsystem,
                    visionSubsystem,
                    () -> manualTurretMode,
                    () -> coDriverGamepad.getLeftX()
            ));
        }
    }

    @Override
    protected double getSuggestedShooterVelocity() {
        if (limelightSubsystem != null && limelightSubsystem.hasValidTarget()) {
            double limelightDistance = limelightSubsystem.calculateDistanceInches();
            double vel = BallisticsCalculator.computeTargetVelocityTps(limelightDistance);
            if (!Double.isNaN(vel) && vel >= TurretShooterSubsystem.outtakeVelocityShort) {
                return vel;
            }
        }
        // Fallback to Odometry distance calculation
        return super.getSuggestedShooterVelocity();
    }
}

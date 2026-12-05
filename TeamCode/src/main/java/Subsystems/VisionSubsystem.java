package Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import com.pedropathing.math.Pose;
import util.HiveGoalTracker;

/**
 * VisionSubsystem — Pinpoint Odometry goal aiming and turret tracking.
 *
 * Field Specifications (Switched X/Y Axes):
 * - Field Size: 144in x 144in (Origin (0,0) at bottom-left)
 * - Robot Size: 17.5in Wide x 14.5in Long
 * - Red Start Pose: (72, 72, 90°)
 * - Blue Start Pose: (72, 72, 90°) — Blue only flips the drive controls 180°
 * - Red Alliance Goals:  (60in, 60in) and (84in, 60in)
 * - Blue Alliance Goals: (60in, 84in) and (84in, 84in)
 */
public class VisionSubsystem extends SubsystemBase {

    private final Telemetry telemetry;
    private final TurretSubsystem turretSubsystem;
    private final DriveSubsystem driveSubsystem;

    public enum Alliance { RED, BLUE }
    private Alliance currentAlliance = Alliance.RED;
    private HiveGoalTracker goalTracker;

    // Field & Robot Dimensions (in inches)
    public static final double FIELD_SIZE_INCHES = 144.0;
    public static final double FIELD_MID_Y_INCHES = 72.0;

    public static final double ROBOT_WIDTH_INCHES = 17.5;
    public static final double ROBOT_LENGTH_INCHES = 14.5;

    // ────────────────────────── Starting & Relocalize Poses ──────────────────
    // Default TeleOp fallback starting pose (7.413", 118.0", 180°)
    public static final Pose RED_START_POSE = new Pose(7.413, 118.0, Math.toRadians(180.0));
    public static final Pose BLUE_START_POSE = new Pose(136.75, 80.75, Math.toRadians(180.0));
    // Relocalize pose at corner (0, 144) facing the opposite wall (270°)
    public static final Pose RED_GARDEN_RELOCALIZE_POSE = new Pose(0.0, 144.0, Math.toRadians(270.0));
    public static final Pose BLUE_GARDEN_RELOCALIZE_POSE = new Pose(144.0, 144.0, Math.toRadians(270.0));
    public static final Pose TOP_LEFT_RELOCALIZE_POSE = new Pose(0.0, 144.0, Math.toRadians(270.0));

    // Turret Zero / Center Offset in degrees (0.0° points straight forward relative to robot)
    public static double TURRET_ZERO_OFFSET_DEG = 0.0;

    // MUST be true so +CCW relative angle (target to left) turns turret left (< 100°)
    public static boolean INVERT_TURRET_DIRECTION = true;

    public VisionSubsystem(HardwareMap hardwareMap, Telemetry telemetry, 
                           TurretSubsystem turretSubsystem, DriveSubsystem driveSubsystem) {
        this.telemetry = telemetry;
        this.turretSubsystem = turretSubsystem;
        this.driveSubsystem = driveSubsystem;
        this.goalTracker = new HiveGoalTracker(currentAlliance);
    }

    public void setAlliance(Alliance alliance) {
        this.currentAlliance = alliance;
        this.goalTracker = new HiveGoalTracker(alliance);
    }

    public Alliance getAlliance() {
        return currentAlliance;
    }

    public HiveGoalTracker getGoalTracker() {
        return goalTracker;
    }

    public Pose getStartPose(Alliance alliance) {
        return (alliance == Alliance.RED) ? RED_START_POSE : BLUE_START_POSE;
    }

    public Pose getGardenRelocalizePose(Alliance alliance) {
        return (alliance == Alliance.RED) ? RED_GARDEN_RELOCALIZE_POSE : BLUE_GARDEN_RELOCALIZE_POSE;
    }

    public Pose getTopLeftRelocalizePose() {
        return TOP_LEFT_RELOCALIZE_POSE;
    }

    @Override
    public void periodic() {
        if (driveSubsystem == null) return;

        Pose robotPose = driveSubsystem.getPose();
        goalTracker.update(robotPose);
        double turretAngle = calculateOdometryTurretAngle(robotPose);

        if (telemetry != null) {
            telemetry.addData("Alliance", currentAlliance);
            telemetry.addData("Robot Pose", String.format("(%.1fin, %.1fin, %.1f°)", 
                    robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading())));
            telemetry.addData("Target Goal", String.format("%s (%.1fin, %.1fin)", 
                    goalTracker.isTargetingFar() ? "FAR" : "NEAR",
                    goalTracker.getTargetX(), goalTracker.getTargetY()));
            telemetry.addData("Goal Distance (in)", "%.1f", goalTracker.getDistanceInches());
            telemetry.addData("Target Turret Angle (deg)", "%.1f", turretAngle);
        }
    }

    /**
     * Calculates the required turret angle to aim directly at the active goal using
     * Pinpoint Odometry (Pedro Pathing robot pose) synchronized with HiveGoalTracker.
     *
     * @return Required turret angle in degrees, clamped to [0, 200].
     */
    public double calculateOdometryTurretAngle() {
        if (driveSubsystem == null) return TURRET_ZERO_OFFSET_DEG;
        return calculateOdometryTurretAngle(driveSubsystem.getPose());
    }

    /**
     * Calculates the required turret angle for any specified robot pose.
     *
     * @param robotPose Current robot pose in field coordinates.
     * @return Required turret angle in degrees, clamped to [0, 200].
     */
    public double calculateOdometryTurretAngle(Pose robotPose) {
        if (robotPose == null) return TURRET_ZERO_OFFSET_DEG;
        goalTracker.update(robotPose);

        // Target heading towards the goal in field frame
        double globalGoalAngle = goalTracker.getTargetHeadingRad();

        // Relative angle from robot's heading to goal (in radians)
        double relativeAngleRad = HiveGoalTracker.normalizeAngle(globalGoalAngle - robotPose.heading());
        double relativeAngleDeg = Math.toDegrees(relativeAngleRad);

        // Normalize relative angle into [-90°, +90°] turret sweep range for rear-facing robot orientations
        if (relativeAngleDeg > 90.0) {
            relativeAngleDeg -= 180.0;
        } else if (relativeAngleDeg < -90.0) {
            relativeAngleDeg += 180.0;
        }

        if (INVERT_TURRET_DIRECTION) {
            relativeAngleDeg = -relativeAngleDeg;
        }

        // Apply turret center offset
        double commandedAngle = relativeAngleDeg + TURRET_ZERO_OFFSET_DEG;

        // Clamp to physical limits [MIN_ANGLE_DEG, MAX_ANGLE_DEG]
        return Math.max(TurretSubsystem.MIN_ANGLE_DEG, Math.min(TurretSubsystem.MAX_ANGLE_DEG, commandedAngle));
    }
}

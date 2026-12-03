package opMode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.List;
import java.util.Locale;

import Subsystems.FlowerSubsystem;
import Subsystems.IntakeSubsystem;
import Subsystems.TransferSubsystem;
import Subsystems.TurretShooterSubsystem;
import Subsystems.TurretSubsystem;
import Subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import util.PoseStorage;

/**
 * twoTiptwoFlowerRed — Autonomous OpMode for Red Alliance.
 *
 * <h3>Routine Sequence</h3>
 * <ol>
 *   <li><b>Start</b>: Shoots initial load while stopped.</li>
 *   <li><b>Path 1</b>: Drives to Flower 1. Flower mech lowers 5" before path end.</li>
 *   <li><b>Flower 1 Intake</b>: Intake runs for 2.5 seconds at Flower 1 while stopped.</li>
 *   <li><b>Path 2</b>: Drives to position 2.</li>
 *   <li><b>Flower 1 Raise</b>: Flower mech raises back up at end of Path 2.</li>
 *   <li><b>Path 3</b>: Drives to position 3.</li>
 *   <li><b>Score 2</b>: Shoots load while stopped at end of Path 3.</li>
 *   <li><b>Path 4</b>: Drives to Flower 2. Flower mech lowers 5" before path end.</li>
 *   <li><b>Flower 2 Intake</b>: Intake runs for 2.5 seconds at Flower 2 while stopped.</li>
 *   <li><b>Path 5</b>: Drives to position 5. Flower mech raises back up.</li>
 *   <li><b>Score 3</b>: Shoots load while stopped at end of Path 5 (before Path 6).</li>
 *   <li><b>Path 6</b>: Drives to final parked position (point6).</li>
 * </ol>
 *
 * <p>Continuous turret goal tracking is active across the entire routine while moving and stopped.</p>
 */
@Autonomous(name = "twoTiptwoFlowerRed", group = "Autonomous")
public class twoTiptwoFlowerRed extends OpMode {

    // ── PedroPathing & Hardware ──────────────────────────────────────────────
    private Follower follower;
    private List<LynxModule> allHubs;

    // ── Subsystems ────────────────────────────────────────────────────────────
    private FlowerSubsystem flowerSubsystem;
    private IntakeSubsystem intakeSubsystem;
    private TransferSubsystem transferSubsystem;
    private TurretShooterSubsystem turretShooterSubsystem;
    private TurretSubsystem turretSubsystem;
    private VisionSubsystem visionSubsystem;

    // ── Timing Constants (ms) ────────────────────────────────────────────────
    private static final long INITIAL_SHOOT_DURATION_MS = 1750;
    private static final long SHOOT_DURATION_MS         = 1750;
    private static final long FLOWER_INTAKE_DURATION_MS = 2500; // 2.5 seconds
    private static final long SERVO_RAISE_DURATION_MS   = 300;

    // ── Poses & Waypoints ─────────────────────────────────────────────────────
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start          = poseFactory.of(62.3992, 7.8634, 90.0);
    private final Pose point1         = poseFactory.of(11.5965, 46.8105, -178.9197);
    private final Pose point1Control1 = poseFactory.of(57.7245, 47.6804, 0.0);
    private final Pose point2         = poseFactory.of(18.9299, 46.815, -179.965);
    private final Pose point3Start    = poseFactory.of(18.9299, 46.815, -180.0);
    private final Pose point3         = poseFactory.of(59.4256, 119.0095, 270.0);
    private final Pose point3Control1 = poseFactory.of(30.2782, 104.7529, 0.0);
    private final Pose point4Start    = poseFactory.of(59.4256, 119.0095, 270.0);
    private final Pose point4         = poseFactory.of(46.3362, 128.3101, 90.0);
    private final Pose point4Control1 = poseFactory.of(46.033, 116.4712, 0.0);
    private final Pose point5         = poseFactory.of(46.3818, 118.4409, 90.0);
    private final Pose point6Start    = poseFactory.of(46.3818, 118.4409, 270.0);
    private final Pose point6         = poseFactory.of(10.7931, 118.011, 180.0);

    // ── Trajectory Paths ──────────────────────────────────────────────────────
    private Path path1;
    private Path path2;
    private Path path3;
    private Path path4;
    private Path path5;
    private Path path6;

    // ── Autonomous State Machine ──────────────────────────────────────────────
    public enum PathState {
        START,
        SHOOT_INITIAL_LOAD,
        PATH_1,
        INTAKE_FLOWER_1,
        PATH_2,
        FLOWER_1_RAISE,
        PATH_3,
        SHOOT_PATH3_LOAD,
        PATH_4,
        INTAKE_FLOWER_2,
        PATH_5,
        FLOWER_2_RAISE,
        SHOOT_PATH5_LOAD,
        PATH_6,
        PARKED
    }

    private PathState pathState = PathState.START;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime opModeTimer = new ElapsedTime();

    @Override
    public void init() {
        // 1. Configure LynxModule bulk caching for fast execution
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 2. Initialize PedroPathing follower & starting pose
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // 3. Initialize robot mechanisms and subsystems
        flowerSubsystem = new FlowerSubsystem(hardwareMap, telemetry);
        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry);
        transferSubsystem = new TransferSubsystem(hardwareMap, telemetry);
        turretSubsystem = new TurretSubsystem(hardwareMap, telemetry);
        turretShooterSubsystem = new TurretShooterSubsystem(hardwareMap, telemetry);
        visionSubsystem = new VisionSubsystem(hardwareMap, telemetry, turretSubsystem, null);

        // Configure Vision Alliance perspective to Red
        visionSubsystem.setAlliance(VisionSubsystem.Alliance.RED);

        // 4. Build PedroPathing trajectory paths
        buildPaths();

        telemetry.addLine(">> twoTiptwoFlowerRed Autonomous Initialized!");
        telemetry.addData("Start Pose", String.format(Locale.US, "(%.1f\", %.1f\", %.1f°)",
                start.x(), start.y(), Math.toDegrees(start.heading())));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        flowerSubsystem.setAngle0();
    }

    @Override
    public void start() {
        opModeTimer.reset();
        setPathState(PathState.SHOOT_INITIAL_LOAD);
    }

    @Override
    public void loop() {
        // 1. Clear LynxModule bulk cache at loop top
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        // 2. Update PedroPathing follower and autonomous state machine
        follower.update();
        trackGoalAndAim(); // Continuous goal tracking while moving and stopped
        autonomousPathUpdate();

        // 3. Update mechanism periodic loops
        flowerSubsystem.periodic();
        intakeSubsystem.periodic();
        transferSubsystem.periodic();
        turretShooterSubsystem.periodic();
        turretSubsystem.periodic();
        visionSubsystem.periodic();

        // 4. Save current pose continuously so TeleOp has the exact pose if stopped early or finished
        Pose currentPose = follower.pose();
        PoseStorage.currentPose = currentPose;

        // 5. Telemetry diagnostics
        telemetry.addData("Path State", pathState);
        telemetry.addData("Follower Busy", follower.isBusy());
        telemetry.addData("Pose", String.format(Locale.US, "(%.1f\", %.1f\", %.1f°)",
                currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading())));
        telemetry.addData("Flower Servo", flowerSubsystem.is90Deg() ? "90° (CCW Deployed)" : "0° (CW Raised)");
        telemetry.addData("Shooter RPM", "%.0f / %.0f", turretShooterSubsystem.getCurrentRPM(), turretShooterSubsystem.getTargetRPM());
        telemetry.addData("Elapsed Time (s)", String.format(Locale.US, "%.2f", opModeTimer.seconds()));
        telemetry.update();
    }

    private void buildPaths() {
        path1 = Paths.curve(start, point1Control1, point1).tangent();
        path2 = Paths.line(point1, point2).reverseTangent();
        path3 = Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
        path4 = Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
        path5 = Paths.line(point4, point5).constant(point5);
        path6 = Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    private void autonomousPathUpdate() {
        switch (pathState) {
            case START:
                setPathState(PathState.SHOOT_INITIAL_LOAD);
                break;

            case SHOOT_INITIAL_LOAD:
                // 1. Initial Start: Shoot initial load while stopped
                trackGoalAndAim();
                turretShooterSubsystem.setTargetVelocity(TurretShooterSubsystem.outtakeVelocityShort);
                transferSubsystem.spinProportional(0.75);
                intakeSubsystem.spinIn(1.0);

                if (stateTimer.milliseconds() >= INITIAL_SHOOT_DURATION_MS) {
                    intakeSubsystem.stop();
                    transferSubsystem.stop();
                    turretShooterSubsystem.stop();
                    setPathState(PathState.PATH_1);
                }
                break;

            case PATH_1:
                // Lower flower mech 5" before reaching point1 on Path 1
                double distToPoint1 = Math.hypot(point1.x() - follower.pose().x(), point1.y() - follower.pose().y());
                if (distToPoint1 <= 6.0) {
                    flowerSubsystem.setAngle90();
                    intakeSubsystem.spinIn(1.0);
                }

                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.INTAKE_FLOWER_1);
                }
                break;

            case INTAKE_FLOWER_1:
                // End of Path 1: Run intake for 2.5 seconds at Flower 1 while stopped
                flowerSubsystem.setAngle90();
                intakeSubsystem.spinIn(1.0);
                transferSubsystem.stop();

                if (stateTimer.milliseconds() >= FLOWER_INTAKE_DURATION_MS) {
                    setPathState(PathState.PATH_2);
                }
                break;

            case PATH_2:
                // Follow Path 2 to point2
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.FLOWER_1_RAISE);
                }
                break;

            case FLOWER_1_RAISE:
                // End of Path 2: Raise flower mech & stop intake
                flowerSubsystem.setAngle0();
                intakeSubsystem.stop();
                transferSubsystem.stop();

                if (stateTimer.milliseconds() >= SERVO_RAISE_DURATION_MS) {
                    setPathState(PathState.PATH_3);
                }
                break;

            case PATH_3:
                // Follow Path 3 to point3
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.SHOOT_PATH3_LOAD);
                }
                break;

            case SHOOT_PATH3_LOAD:
                // End of Path 3: Shoot elements while stopped
                trackGoalAndAim();
                transferSubsystem.spinProportional(0.75);
                intakeSubsystem.spinIn(1.0);

                if (stateTimer.milliseconds() >= SHOOT_DURATION_MS) {
                    intakeSubsystem.stop();
                    transferSubsystem.stop();
                    turretShooterSubsystem.stop();
                    setPathState(PathState.PATH_4);
                }
                break;

            case PATH_4:
                // Lower flower mech 5" before reaching point4 on Path 4
                double distToPoint4 = Math.hypot(point4.x() - follower.pose().x(), point4.y() - follower.pose().y());
                if (distToPoint4 <= 6.0) {
                    flowerSubsystem.setAngle90();
                    intakeSubsystem.spinIn(1.0);
                }

                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.INTAKE_FLOWER_2);
                }
                break;

            case INTAKE_FLOWER_2:
                // End of Path 4: Run intake for 2.5 seconds at Flower 2 while stopped
                flowerSubsystem.setAngle90();
                intakeSubsystem.spinIn(1.0);
                transferSubsystem.stop();

                if (stateTimer.milliseconds() >= FLOWER_INTAKE_DURATION_MS) {
                    setPathState(PathState.PATH_5);
                }
                break;

            case PATH_5:
                // Follow Path 5 to point5
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.FLOWER_2_RAISE);
                }
                break;

            case FLOWER_2_RAISE:
                // End of Path 5: Raise flower mech & stop intake
                flowerSubsystem.setAngle0();
                intakeSubsystem.stop();
                transferSubsystem.stop();

                if (stateTimer.milliseconds() >= SERVO_RAISE_DURATION_MS) {
                    setPathState(PathState.SHOOT_PATH5_LOAD);
                }
                break;

            case SHOOT_PATH5_LOAD:
                // End of Path 5 (before Path 6): Shoot elements while stopped
                trackGoalAndAim();
                transferSubsystem.spinProportional(0.75);
                intakeSubsystem.spinIn(1.0);

                if (stateTimer.milliseconds() >= SHOOT_DURATION_MS) {
                    intakeSubsystem.stop();
                    transferSubsystem.stop();
                    turretShooterSubsystem.stop();
                    setPathState(PathState.PATH_6);
                }
                break;

            case PATH_6:
                // Follow Path 6 to point6 (final park)
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.PARKED);
                }
                break;

            case PARKED:
                // Autonomous completed: stop mechanisms & save pose
                intakeSubsystem.stop();
                transferSubsystem.stop();
                turretShooterSubsystem.stop();
                flowerSubsystem.setAngle0();

                PoseStorage.currentPose = follower.pose();
                follower.hold(point6);
                break;
        }
    }

    private void setPathState(PathState newState) {
        pathState = newState;
        stateTimer.reset();

        switch (newState) {
            case PATH_1:
                follower.follow(path1);
                break;
            case PATH_2:
                follower.follow(path2);
                break;
            case PATH_3:
                follower.follow(path3);
                break;
            case PATH_4:
                follower.follow(path4);
                break;
            case PATH_5:
                follower.follow(path5);
                break;
            case PATH_6:
                follower.follow(path6);
                break;
            default:
                break;
        }
    }

    private void trackGoalAndAim() {
        Pose currentPose = follower.pose();
        visionSubsystem.getGoalTracker().update(currentPose);
        double targetTurretAngle = visionSubsystem.calculateOdometryTurretAngle(currentPose);
        turretSubsystem.setAngle(targetTurretAngle);

        double suggestedVel = visionSubsystem.getGoalTracker().getSuggestedLaunchVelocity();
        double velocity = (Double.isNaN(suggestedVel) || suggestedVel < TurretShooterSubsystem.outtakeVelocityShort)
                ? TurretShooterSubsystem.outtakeVelocityShort
                : suggestedVel;
        turretShooterSubsystem.setTargetVelocity(velocity);
    }
}

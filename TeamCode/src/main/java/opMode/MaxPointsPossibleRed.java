package opMode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.pedropathing.algorithm.ForesightConfig;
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
 * MaxPointsPossibleRed — Comprehensive Maximum Points Autonomous Routine ("max points possible").
 *
 * <h3>Routine Sequence</h3>
 * <ol>
 *   <li><b>Start</b>: Shoots entire initial load while stopped.</li>
 *   <li><b>Path 1 & 1_2</b>: Drives linear paths 1 and 1_2.</li>
 *   <li><b>Path 3</b>: Drives Path 3 while running intake.</li>
 *   <li><b>Path 4 & Score 2</b>: Drives Path 4 to point4, stops and shoots full load.</li>
 *   <li><b>Path 5 & Flower 1 Down</b>: Drives Path 5 to point5, deploys flower mech down & runs intake.</li>
 *   <li><b>Path 6, 7 & Flower 1 Up</b>: Drives Path 6 & 7 intaking, then raises flower mech at point7.</li>
 *   <li><b>Path 8 & Score 3</b>: Drives Path 8 to point8, stops and shoots load.</li>
 *   <li><b>Flower 2 Down & Path 9</b>: Deploys flower mech down BEFORE starting Path 9 and intakes during Path 9.</li>
 *   <li><b>Path 10 & Score 4 (80% Speed)</b>: Drives Path 10 at 80% speed to point10, stops and shoots load.</li>
 *   <li><b>Path 11 & 12 (80% Speed)</b>: Drives Path 11 at 80% speed, then drives Path 12 to park position at point12.</li>
 * </ol>
 *
 * <p>Continuous turret goal tracking is active across the entire routine while moving and stopped.</p>
 */
@Autonomous(name = "max points possible", group = "Autonomous")
public class MaxPointsPossibleRed extends OpMode {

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
    private static final long SERVO_RAISE_DURATION_MS   = 300;

    // ── Poses & Waypoints (Optimized & Straightened for 0 Strafe on Linear Paths) ──
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start          = poseFactory.of(62.6, 7.8128, 90.0);
    private final Pose point1         = poseFactory.of(62.6, 18.5, 90.0);
    private final Pose path1Start     = poseFactory.of(62.6, 18.5, 90.0);
    private final Pose path1Way       = poseFactory.of(12.5767, 18.5, 270.0);
    private final Pose point3         = poseFactory.of(8.4888, 9.0078, 270.0);
    private final Pose point4         = poseFactory.of(57.6169, 118.5468, 270.0);
    private final Pose point4Control1 = poseFactory.of(16.4675, 101.736, 0.0);
    private final Pose point5Start    = poseFactory.of(57.6169, 118.5468, 90.0);
    private final Pose point5         = poseFactory.of(22.5621, 47.0, 180.0);
    private final Pose point5Control1 = poseFactory.of(22.512, 101.8609, 0.0);
    private final Pose point6         = poseFactory.of(11.8661, 47.0, -179.5868);
    private final Pose point7         = poseFactory.of(22.5888, 47.0, 178.8808);
    private final Pose point8Start    = poseFactory.of(22.5888, 47.0, 180.0);
    private final Pose point8         = poseFactory.of(57.2829, 118.5127, 270.0);
    private final Pose point8Control1 = poseFactory.of(24.6884, 117.0104, 0.0);
    private final Pose point9         = poseFactory.of(46.7369, 129.007, 88.3682);
    private final Pose point9Control1 = poseFactory.of(46.3927, 116.9242, 0.0);
    private final Pose point10        = poseFactory.of(58.4, 22.6381, 90.0);
    private final Pose point10Control1= poseFactory.of(62.9585, 91.6301, 0.0);
    private final Pose point11        = poseFactory.of(58.4, 118.25, 90.0527);
    private final Pose point12        = poseFactory.of(9.9268, 118.25, 0.0677);

    // ── Trajectory Paths ──────────────────────────────────────────────────────
    private Path path1;
    private Path path1_2;
    private Path path3;
    private Path path4;
    private Path path5;
    private Path path6;
    private Path path7;
    private Path path8;
    private Path path9;
    private Path path10;
    private Path path11;
    private Path path12;

    // ── Autonomous State Machine ──────────────────────────────────────────────
    public enum PathState {
        START,
        SHOOT_INITIAL_LOAD,
        PATH_1,
        PATH_1_2,
        PATH_3,
        PATH_4,
        SHOOT_PATH4_LOAD,
        PATH_5,
        PATH_6,
        PATH_7,
        FLOWER_1_RAISE,
        PATH_8,
        SHOOT_PATH8_LOAD,
        FLOWER_2_LOWER,
        PATH_9,
        PATH_10,
        SHOOT_PATH10_LOAD,
        PATH_11,
        PATH_12,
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

        telemetry.addLine(">> MaxPointsPossibleRed Autonomous Initialized!");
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
        trackGoalAndAim(); // Continuous turret goal tracking while moving and stopped
        autonomousPathUpdate();

        // 3. Update mechanism periodic loops
        flowerSubsystem.periodic();
        intakeSubsystem.periodic();
        transferSubsystem.periodic();
        turretShooterSubsystem.periodic();
        turretSubsystem.periodic();
        visionSubsystem.periodic();

        // 4. Save current pose continuously so TeleOp has exact pose if stopped early or finished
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
        path1   = Paths.line(start, point1).constant(point1);
        path1_2 = Paths.line(path1Start, path1Way).linear(path1Start, path1Way);
        path3   = Paths.line(path1Way, point3).constant(point3);
        path4   = Paths.curve(point3, point4Control1, point4).constant(point4);
        path5   = Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
        path6   = Paths.line(point5, point6).tangent();
        path7   = Paths.line(point6, point7).reverseTangent();
        path8   = Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
        path9   = Paths.curve(point8, point9Control1, point9).tangent();
        path10  = Paths.curve(point9, point10Control1, point10).constant(point10);
        path11  = Paths.line(point10, point11).tangent();
        path12  = Paths.line(point11, point12).reverseTangent();
    }

    private void autonomousPathUpdate() {
        switch (pathState) {
            case START:
                setPathState(PathState.SHOOT_INITIAL_LOAD);
                break;

            case SHOOT_INITIAL_LOAD:
                // 1. Initial Start: Shoot entire load while stopped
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
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.PATH_1_2);
                }
                break;

            case PATH_1_2:
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.PATH_3);
                }
                break;

            case PATH_3:
                // Run intake while driving Path 3
                intakeSubsystem.spinIn(1.0);

                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.PATH_4);
                }
                break;

            case PATH_4:
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.SHOOT_PATH4_LOAD);
                }
                break;

            case SHOOT_PATH4_LOAD:
                // End of Path 4: Shoot entire load while stopped
                trackGoalAndAim();
                transferSubsystem.spinProportional(0.75);
                intakeSubsystem.spinIn(1.0);

                if (stateTimer.milliseconds() >= SHOOT_DURATION_MS) {
                    intakeSubsystem.stop();
                    transferSubsystem.stop();
                    turretShooterSubsystem.stop();
                    setPathState(PathState.PATH_5);
                }
                break;

            case PATH_5:
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    // Lower flower mech at end of Path 5
                    flowerSubsystem.setAngle90();
                    intakeSubsystem.spinIn(1.0);
                    setPathState(PathState.PATH_6);
                }
                break;

            case PATH_6:
                flowerSubsystem.setAngle90();
                intakeSubsystem.spinIn(1.0);

                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.PATH_7);
                }
                break;

            case PATH_7:
                flowerSubsystem.setAngle90();
                intakeSubsystem.spinIn(1.0);

                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.FLOWER_1_RAISE);
                }
                break;

            case FLOWER_1_RAISE:
                // At end of Path 7: Raise flower mech & stop intake
                flowerSubsystem.setAngle0();
                intakeSubsystem.stop();
                transferSubsystem.stop();

                if (stateTimer.milliseconds() >= SERVO_RAISE_DURATION_MS) {
                    setPathState(PathState.PATH_8);
                }
                break;

            case PATH_8:
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.SHOOT_PATH8_LOAD);
                }
                break;

            case SHOOT_PATH8_LOAD:
                // End of Path 8: Shoot entire load while stopped
                trackGoalAndAim();
                transferSubsystem.spinProportional(0.75);
                intakeSubsystem.spinIn(1.0);

                if (stateTimer.milliseconds() >= SHOOT_DURATION_MS) {
                    intakeSubsystem.stop();
                    transferSubsystem.stop();
                    turretShooterSubsystem.stop();
                    setPathState(PathState.FLOWER_2_LOWER);
                }
                break;

            case FLOWER_2_LOWER:
                // Lower flower mech BEFORE starting Path 9
                flowerSubsystem.setAngle90();
                intakeSubsystem.spinIn(1.0);

                if (stateTimer.milliseconds() >= SERVO_RAISE_DURATION_MS) {
                    setPathState(PathState.PATH_9);
                }
                break;

            case PATH_9:
                // Drive Path 9 while flower mech is down & intaking
                flowerSubsystem.setAngle90();
                intakeSubsystem.spinIn(1.0);

                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.PATH_10);
                }
                break;

            case PATH_10:
                // Drive Path 10 at 80% speed
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.SHOOT_PATH10_LOAD);
                }
                break;

            case SHOOT_PATH10_LOAD:
                // End of Path 10: Shoot load while stopped
                trackGoalAndAim();
                transferSubsystem.spinProportional(0.75);
                intakeSubsystem.spinIn(1.0);

                if (stateTimer.milliseconds() >= SHOOT_DURATION_MS) {
                    intakeSubsystem.stop();
                    transferSubsystem.stop();
                    turretShooterSubsystem.stop();
                    setPathState(PathState.PATH_11);
                }
                break;

            case PATH_11:
                // Drive Path 11 at 80% speed
                if (!follower.isBusy() || follower.atParametricEnd()) {
                    setPathState(PathState.PATH_12);
                }
                break;

            case PATH_12:
                // Drive Path 12 to park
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
                follower.hold(point12);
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
            case PATH_1_2:
                follower.follow(path1_2);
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
            case PATH_7:
                follower.follow(path7);
                break;
            case PATH_8:
                follower.follow(path8);
                break;
            case PATH_9:
                follower.follow(path9);
                break;
            case PATH_10:
                Constants.foresightConfig.maxVelocityConstraint.set(0.80);
                follower.follow(path10);
                break;
            case PATH_11:
                Constants.foresightConfig.maxVelocityConstraint.set(0.80);
                follower.follow(path11);
                break;
            case PATH_12:
                Constants.foresightConfig.maxVelocityConstraint.set(ForesightConfig.Constraint.NONE);
                follower.follow(path12);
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

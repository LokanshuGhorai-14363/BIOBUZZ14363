package opMode;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.bylazar.gamepad.GamepadManager;
import com.bylazar.telemetry.Plugin;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

import Commands.GoalTrackingDriveCommand;
import Commands.IntakeOutCommand;
import Commands.RelocalizeCommand;
import Commands.TurretTrackGoalCommand;

import Subsystems.DriveSubsystem;
import Subsystems.FlowerSubsystem;
import Subsystems.IntakeSubsystem;
import Subsystems.TransferSubsystem;
import Subsystems.TurretShooterSubsystem;
import Subsystems.TurretSubsystem;
import Subsystems.VisionSubsystem;
import Subsystems.VisionSubsystem.Alliance;

import util.HiveGoalTracker;
import util.MultipleTelemetry;
import util.PoseStorage;

/**
 * VisionTeleOp — Unified Single-Driver Competition TeleOp Base Class.
 *
 * <h3>Design Philosophy: Shortest Cycle Times</h3>
 * Designed for single-driver operation where chassis maneuvering, dynamic intake,
 * continuous goal tracking, and automated scoring occur in parallel without blocking.
 *
 * <h3>Loop Performance Guarantees</h3>
 * <ul>
 *   <li>Manual LynxModule bulk caching: exactly one bulk read per Hub per loop.</li>
 *   <li>{@link HiveGoalTracker} integrated via {@link VisionSubsystem}: computes goal
 *       vectors, distance, hysteresis, and heading error once per loop; all subsystems
 *       and commands read from cache.</li>
 *   <li>100% non-blocking command execution.</li>
 * </ul>
 *
 * <h3>Single-Driver Gamepad 1 Mapping</h3>
 * <ul>
 *   <li><b>Left Stick</b>: Field-centric translation (forward / strafe).</li>
 *   <li><b>Right Stick X</b>: Manual chassis rotation (overrides auto-aim).</li>
 *   <li><b>Left Trigger</b>: Intake IN (analog proportional).</li>
 *   <li><b>Right Trigger</b>: Intake + Transfer (analog proportional).</li>
 *   <li><b>B Button</b>: Intake + Transfer (full power, held).</li>
 *   <li><b>Left Bumper</b>: Eject / Reverse Intake + Transfer (held).</li>
 *   <li><b>Right Bumper</b>: Shooter Flywheel ON / OFF toggle.</li>
 *   <li><b>D-Pad Up</b>: Relocalize at Gardens (Red (0,0), Blue (144,144)).</li>
 *   <li><b>D-Pad Down</b>: IMU Reset / Field-centric heading reset.</li>
 * </ul>
 */
public abstract class VisionTeleOp extends CommandOpMode {

    protected DriveSubsystem         driveSubsystem;
    protected IntakeSubsystem        intakeSubsystem;
    protected TransferSubsystem      transferSubsystem;
    protected TurretShooterSubsystem turretShooterSubsystem;
    protected TurretSubsystem        turretSubsystem;
    protected VisionSubsystem        visionSubsystem;
    protected FlowerSubsystem        flowerSubsystem;

    protected HiveGoalTracker  goalTracker;
    protected GamepadEx        driverGamepad;
    protected GamepadEx        coDriverGamepad;
    protected List<LynxModule> allHubs;
    protected final ElapsedTime loopTimer = new ElapsedTime();
    protected final ElapsedTime telemetryTimer = new ElapsedTime();
    private static final double TELEMETRY_INTERVAL_MS = 10.0; // 50 Hz Driver Station refresh rate (fast telemetry)

    private final Alliance alliance;
    private boolean autoAimEnabled = false; // Disabled by default so chassis won't fight manual driver rotation
    private boolean dynamicVelocityEnabled = true;

    // Gamepad 2 (Co-Driver) Manual Turret Control State
    protected boolean manualTurretMode = false; // false = Auto-Tracking, true = Manual (Gamepad 2 Left Stick X)

    public VisionTeleOp(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void initialize() {
        // Clear subsystems/commands left in the singleton scheduler by a previous OpMode that
        // crashed (FTCLib only resets it when an OpMode ends normally). Stale subsystems from
        // those runs caused NPEs in periodic() at START (e.g. IntakeSubsystem line 63).
        CommandScheduler.getInstance().reset();

        try {
            this.telemetry = new MultipleTelemetry(
                    this.telemetry,
                    Plugin.INSTANCE.getManager().getWrapper()
            );
        } catch (Throwable ignored) {}

        // Fast telemetry update transmission interval (20ms = 50Hz)
        telemetry.setMsTransmissionInterval(20);

        // 1. Manual LynxModule bulk caching (one bulk read per loop)
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // 2. Instantiate subsystems
        driveSubsystem         = new DriveSubsystem(hardwareMap, telemetry);
        intakeSubsystem        = new IntakeSubsystem(hardwareMap, telemetry);
        transferSubsystem      = new TransferSubsystem(hardwareMap, telemetry);
        turretShooterSubsystem = new TurretShooterSubsystem(hardwareMap, telemetry);
        turretSubsystem        = new TurretSubsystem(hardwareMap, telemetry);
        visionSubsystem        = new VisionSubsystem(hardwareMap, telemetry, turretSubsystem, driveSubsystem);
        flowerSubsystem        = new FlowerSubsystem(hardwareMap, telemetry);

        // 3. Register subsystems with FTCLib CommandScheduler
        register(driveSubsystem, intakeSubsystem, transferSubsystem,
                 turretShooterSubsystem, turretSubsystem, visionSubsystem, flowerSubsystem);

        // 4. Configure Alliance and starting pose
        visionSubsystem.setAlliance(alliance);
        driveSubsystem.setAlliance(alliance);
        goalTracker = visionSubsystem.getGoalTracker();
        Pose startPose = (PoseStorage.currentPose != null)
                ? PoseStorage.currentPose
                : visionSubsystem.getStartPose(alliance);
        driveSubsystem.setPose(startPose);
        goalTracker.update(startPose);

        // Aim turret at active goal immediately on init
        double initialTurretAngle = visionSubsystem.calculateOdometryTurretAngle(startPose);
        turretSubsystem.setAngle(initialTurretAngle);
        turretSubsystem.periodic();

        // 5. Gamepad setup
        driverGamepad   = new GamepadEx(gamepad1);
        coDriverGamepad = new GamepadEx(gamepad2);

        // 6. Default Commands (non-blocking, running in background every loop)
        configureDefaultCommands();

        // 7. Button & Trigger bindings
        configureBindings();

        // 8. Start shooter flywheel spinning by default
        spinUpFlywheelGuaranteed();

        telemetry.addLine(">> Vision TeleOp Initialized (Single-Driver Mode)");
        telemetry.addData(">> Alliance", alliance);
        telemetry.addData(">> Auto-Aim", autoAimEnabled ? "ACTIVE" : "DISABLED");
        telemetry.addData(">> Start Pose", String.format("(%.1f\", %.1f\", %.1f°)",
                startPose.x(), startPose.y(), Math.toDegrees(startPose.heading())));
        telemetry.update();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initialize();

        // Continuous goal tracking & telemetry update during INIT loop before driver presses START
        while (!isStarted() && !isStopRequested()) {
            if (allHubs != null) {
                for (LynxModule hub : allHubs) {
                    hub.clearBulkCache();
                }
            }
            Pose pose = driveSubsystem.getPose();
            if (goalTracker != null) {
                goalTracker.update(pose);
            }
            double targetTurretAngle = visionSubsystem.calculateOdometryTurretAngle(pose);
            turretSubsystem.setAngle(targetTurretAngle);
            turretSubsystem.periodic();

            // Transmit telemetry to Driver Station & Panels web dashboard
            telemetry.addLine(">> Vision TeleOp Initialized (Single-Driver Mode)");
            telemetry.addData(">> Alliance", alliance);
            telemetry.addData(">> Target Goal", String.format("%s (%.1f\", %.1f\")",
                    goalTracker.isTargetingFar() ? "FAR" : "NEAR",
                    goalTracker.getTargetX(), goalTracker.getTargetY()));
            telemetry.addData(">> Target Turret Angle", String.format("%.1f°", targetTurretAngle));
            telemetry.addData(">> Start Pose", String.format("(%.1f\", %.1f\", %.1f°)",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading())));
            telemetry.update();
            idle();
        }

        // Run scheduler once match is active
        while (!isStopRequested() && opModeIsActive()) {
            run();
        }
        reset();
    }

    protected void configureDefaultCommands() {
        // Default Drive: Field-centric with PID auto-aim toward active HIVE goal
        driveSubsystem.setDefaultCommand(new GoalTrackingDriveCommand(
                driveSubsystem,
                goalTracker,
                // Same stick mapping as BasicFieldCentricTeleOp (raw gamepad, +fwd, +left, +CCW)
                () -> -gamepad1.left_stick_y,
                () -> -gamepad1.left_stick_x,
                () -> -gamepad1.right_stick_x,
                () ->  autoAimEnabled
        ));

        // Default Turret: Continuous odometry goal tracking OR manual Co-Driver stick control
        turretSubsystem.setDefaultCommand(new TurretTrackGoalCommand(
                turretSubsystem,
                visionSubsystem,
                () -> manualTurretMode,
                () -> coDriverGamepad.getLeftX()
        ));
    }

    private void configureBindings() {
        // ── Left Trigger: Just Intake (Analog Proportional) ───────────────────
        new Trigger(() -> driverGamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.05
                       || gamepad1.left_trigger > 0.05)
                .whileActiveContinuous(() -> {
                    double triggerVal = Math.max(driverGamepad.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER), gamepad1.left_trigger);
                    double power = (triggerVal > 0.05) ? Math.max(0.75, triggerVal) : 1.0;
                    intakeSubsystem.spinIn(power);
                })
                .whenInactive(() -> intakeSubsystem.stop());

        // ── Right Trigger: Flower Servo (-5.1) + Intake while held ────────────
        Trigger rightTrigger = new Trigger(() -> driverGamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.05
                                             || gamepad1.right_trigger > 0.05);

        rightTrigger.whileActiveContinuous(() -> {
            double triggerVal = Math.max(driverGamepad.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER), gamepad1.right_trigger);
            double power = (triggerVal > 0.05) ? Math.max(0.75, triggerVal) : 1.0;
            flowerSubsystem.setAngle90();
            intakeSubsystem.spinIn(power);
        })
        .whenInactive(() -> {
            flowerSubsystem.setAngle0();
            intakeSubsystem.stop();
        });

        // ── B Button (Shoot Button): Intake + Transfer + Shooter Flywheel (Waits for Transfer Pre-Trigger Lead) ──
        new GamepadButton(driverGamepad, GamepadKeys.Button.B)
                .whileHeld(() -> {
                    if (!turretShooterSubsystem.isSpinning()) {
                        spinUpFlywheelGuaranteed();
                    }
                    intakeSubsystem.spinIn(1.0);
                    if (turretShooterSubsystem.isReadyForTransfer()) {
                        transferSubsystem.spinProportional(0.75);
                    } else {
                        transferSubsystem.stop();
                    }
                })
                .whenReleased(() -> {
                    intakeSubsystem.stop();
                    transferSubsystem.stop();
                });

        // ── Left Bumper: Eject (Intake OUT + Transfer Reverse, no timer) ──────
        new GamepadButton(driverGamepad, GamepadKeys.Button.LEFT_BUMPER)
                .whileHeld(new IntakeOutCommand(intakeSubsystem, transferSubsystem));

        // ── Right Bumper: Flywheel ON / OFF (Toggle) ─────────────────────────
        new GamepadButton(driverGamepad, GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(this::toggleFlywheel);

        // ── D-Pad Up: Relocalize at Gardens (Red (0,0), Blue (144,144)) ──────
        new GamepadButton(driverGamepad, GamepadKeys.Button.DPAD_UP)
                .whenPressed(new RelocalizeCommand(driveSubsystem, visionSubsystem, telemetry));

        // ── D-Pad Down: IMU Reset / Reset Heading ────────────────────────────
        new GamepadButton(driverGamepad, GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(driveSubsystem::resetHeading);

        // ── Gamepad 2 (Co-Driver): Turret Mode & Flywheel Velocity Controls ──
        // A Button: Toggle between Odometry Goal Tracking and Manual Stick Control
        new GamepadButton(coDriverGamepad, GamepadKeys.Button.A)
                .whenPressed(() -> manualTurretMode = !manualTurretMode);

        // B Button: Toggle Active Robot Brake / Anti-Push Hold (Default Active)
        new GamepadButton(coDriverGamepad, GamepadKeys.Button.B)
                .whenPressed(driveSubsystem::toggleActiveBrake);

        // Right Bumper: Increase shooter flywheel velocity target (+50 RPM)
        new GamepadButton(coDriverGamepad, GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(() -> {
                    dynamicVelocityEnabled = false;
                    double currentRPM = turretShooterSubsystem.getTargetRPM();
                    double newRPM = (currentRPM <= 0) ? 4000.0 : currentRPM + 50.0;
                    turretShooterSubsystem.setTargetRPM(newRPM);
                });

        // Left Bumper: Decrease shooter flywheel velocity target (-50 RPM)
        new GamepadButton(coDriverGamepad, GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(() -> {
                    dynamicVelocityEnabled = false;
                    double currentRPM = turretShooterSubsystem.getTargetRPM();
                    double newRPM = Math.max(0.0, currentRPM - 50.0);
                    turretShooterSubsystem.setTargetRPM(newRPM);
                });

        // ── Gamepad 2 (Co-Driver): Turret Re-Zero & Servo Speed Controls ─────
        // D-Pad Up: Re-Zero turret mechanism to current physical position
        new GamepadButton(coDriverGamepad, GamepadKeys.Button.DPAD_UP)
                .whenPressed(() -> {
                    if (turretSubsystem != null) {
                        turretSubsystem.reZero();
                    }
                });

        // D-Pad Right: Increase Turret Speed (+25°/sec for both Manual and Auto Mode)
        new GamepadButton(coDriverGamepad, GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(() -> {
                    TurretSubsystem.TURRET_MAX_SPEED_DEG_PER_SEC = Math.min(400.0, TurretSubsystem.TURRET_MAX_SPEED_DEG_PER_SEC + 25.0);
                });

        // D-Pad Left: Decrease Turret Speed (-25°/sec for both Manual and Auto Mode)
        new GamepadButton(coDriverGamepad, GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(() -> {
                    TurretSubsystem.TURRET_MAX_SPEED_DEG_PER_SEC = Math.max(25.0, TurretSubsystem.TURRET_MAX_SPEED_DEG_PER_SEC - 25.0);
                });
    }

    public void toggleFlywheel() {
        if (turretShooterSubsystem.isSpinning()) {
            turretShooterSubsystem.stop();
        } else {
            spinUpFlywheelGuaranteed();
        }
    }

    protected double getSuggestedShooterVelocity() {
        if (goalTracker == null) return TurretShooterSubsystem.outtakeVelocityShort;
        return goalTracker.getSuggestedLaunchVelocity();
    }

    private void spinUpFlywheelGuaranteed() {
        double calcVel = dynamicVelocityEnabled ? getSuggestedShooterVelocity() : 0.0;
        double targetVelocity = (calcVel < TurretShooterSubsystem.outtakeVelocityShort || Double.isNaN(calcVel))
                ? TurretShooterSubsystem.outtakeVelocityShort
                : calcVel;
        turretShooterSubsystem.setTargetVelocity(targetVelocity);
    }

    @Override
    public void run() {
        loopTimer.reset();

        try {
            GamepadManager mgr1 = com.bylazar.gamepad.Plugin.INSTANCE.getFirstManager();
            if (Math.abs(mgr1.getLeftStickX()) > 0.02) gamepad1.left_stick_x = (float) mgr1.getLeftStickX();
            if (Math.abs(mgr1.getLeftStickY()) > 0.02) gamepad1.left_stick_y = (float) mgr1.getLeftStickY();
            if (Math.abs(mgr1.getRightStickX()) > 0.02) gamepad1.right_stick_x = (float) mgr1.getRightStickX();
            if (Math.abs(mgr1.getRightStickY()) > 0.02) gamepad1.right_stick_y = (float) mgr1.getRightStickY();
            if (mgr1.getL2() > 0.02) gamepad1.left_trigger = (float) mgr1.getL2();
            if (mgr1.getR2() > 0.02) gamepad1.right_trigger = (float) mgr1.getR2();
            if (mgr1.getL1()) gamepad1.left_bumper = true;
            if (mgr1.getR1()) gamepad1.right_bumper = true;
            if (mgr1.getCross()) gamepad1.a = true;
            if (mgr1.getCircle()) gamepad1.b = true;
            if (mgr1.getSquare()) gamepad1.x = true;
            if (mgr1.getTriangle()) gamepad1.y = true;
            if (mgr1.getDpadUp()) gamepad1.dpad_up = true;
            if (mgr1.getDpadDown()) gamepad1.dpad_down = true;
            if (mgr1.getDpadLeft()) gamepad1.dpad_left = true;
            if (mgr1.getDpadRight()) gamepad1.dpad_right = true;

            GamepadManager mgr2 = com.bylazar.gamepad.Plugin.INSTANCE.getSecondManager();
            if (Math.abs(mgr2.getLeftStickX()) > 0.02) gamepad2.left_stick_x = (float) mgr2.getLeftStickX();
            if (Math.abs(mgr2.getLeftStickY()) > 0.02) gamepad2.left_stick_y = (float) mgr2.getLeftStickY();
            if (Math.abs(mgr2.getRightStickX()) > 0.02) gamepad2.right_stick_x = (float) mgr2.getRightStickX();
            if (Math.abs(mgr2.getRightStickY()) > 0.02) gamepad2.right_stick_y = (float) mgr2.getRightStickY();
            if (mgr2.getL2() > 0.02) gamepad2.left_trigger = (float) mgr2.getL2();
            if (mgr2.getR2() > 0.02) gamepad2.right_trigger = (float) mgr2.getR2();
            if (mgr2.getL1()) gamepad2.left_bumper = true;
            if (mgr2.getR1()) gamepad2.right_bumper = true;
            if (mgr2.getCross()) gamepad2.a = true;
            if (mgr2.getCircle()) gamepad2.b = true;
            if (mgr2.getSquare()) gamepad2.x = true;
            if (mgr2.getTriangle()) gamepad2.y = true;
        } catch (Throwable ignored) {}

        // 1. Clear LynxModule bulk cache at loop start for fresh single-read
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        // 2. Fetch fresh robot pose from driveSubsystem at the top of main periodic loop
        Pose currentPose = driveSubsystem.getPose();
        if (goalTracker != null) {
            goalTracker.update(currentPose);
        }

        // 3. Dynamically update flywheel velocity while spinning if distance auto-scale is ON
        if (turretShooterSubsystem.isSpinning() && dynamicVelocityEnabled) {
            double dynamicVel = getSuggestedShooterVelocity();
            if (dynamicVel >= TurretShooterSubsystem.outtakeVelocityShort) {
                turretShooterSubsystem.setTargetVelocity(dynamicVel);
            }
        }

        // 4. Run CommandScheduler (executes all subsystem periodic() and active commands)
        super.run();

        // 5. Telemetry diagnostics (Throttled to 10Hz to prevent string allocation & DS I/O loop lag)
        if (telemetryTimer.milliseconds() >= TELEMETRY_INTERVAL_MS) {
            telemetryTimer.reset();
            emitTelemetry(driveSubsystem.getPose());
            telemetry.update();
        }
    }

    private void emitTelemetry(Pose robotPose) {
        telemetry.addLine("──── TELEOP STATUS ────");
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Goal", String.format("%s (%.0f, %.0f) | %.1fin",
                goalTracker.isTargetingFar() ? "FAR" : "NEAR",
                goalTracker.getTargetX(), goalTracker.getTargetY(),
                goalTracker.getDistanceInches()));
        telemetry.addData("Auto-Aim", autoAimEnabled ? "ON" : "OFF");
        telemetry.addData("Active Brake", driveSubsystem.isActiveBrakeEnabled() ? "ACTIVE (Resists Pushing)" : "OFF");
        telemetry.addData("Hdg Err", String.format("%.1f°", goalTracker.getHeadingErrorDeg()));
        telemetry.addData("Turret Mode", manualTurretMode
                ? "MANUAL (Gamepad 2 Stick X Analog @ Max 250°/s)"
                : "AUTO-TRACKING (Odometry)");
        telemetry.addData("Shooter", String.format("%s (%.0f / %.0f RPM)",
                turretShooterSubsystem.getState(),
                turretShooterSubsystem.getCurrentRPM(),
                turretShooterSubsystem.getTargetRPM()));
        telemetry.addData("Pose", String.format("(%.1f, %.1f) %.1f°",
                robotPose.x(), robotPose.y(), Math.toDegrees(robotPose.heading())));
        telemetry.addData("Loop (ms)", String.format("%.1f", loopTimer.milliseconds()));
        telemetry.addLine("───────────────────────");
    }

    public Alliance getAlliance() {
        return alliance;
    }
}

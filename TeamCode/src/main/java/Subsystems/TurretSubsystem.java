package Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * TurretSubsystem — Standard Positional Servo Control for Turret Mechanism.
 *
 * Hardware: 1 Axon MAX Mark 2 Servo ("turretServo") on Servo Port 0.
 * PWM Range: 500 µs to 2250 µs.
 * Center position: 0.50 (1500 µs) = 0° (straight forward).
 */
@Configurable
public class TurretSubsystem extends SubsystemBase {

    private final Servo turretServo;
    private final Telemetry telemetry;

    // Constants for physical turret sweep limits (-100° Left to +100° Right)
    public static double MIN_ANGLE_DEG     = -100.0; // 100° Left of center
    public static double MAX_ANGLE_DEG     = 100.0;  // 100° Right of center
    public static double INITIAL_ANGLE_DEG = 0.0;    // Straight forward center (0°)

    // Axon MAX Mark 2 Servo physical rotation range across PWM_MIN_US - PWM_MAX_US
    public static double SERVO_PHYSICAL_RANGE_DEG = 355.0;

    /**
     * TURRET GEAR RATIO = (Turret Ring Gear Teeth / Servo Gear Teeth)
     */
    public static double TURRET_GEAR_RATIO = 2.0;

    /**
     * SERVO CENTER POSITION (0.0 to 1.0)
     * The PWM position corresponding to 0° (straight forward center).
     * Standard PWM center is 0.50.
     */
    public static double SERVO_CENTER_POSITION = 0.50;

    // Standard Axon MAX Mark 2 Servo PWM limits (in microseconds)
    public static int PWM_MIN_US = 500;
    public static int PWM_MAX_US = 2250;

    // Invert servo movement direction
    public static boolean INVERT_SERVO = true;

    /**
     * Configurable maximum turret sweep speed in degrees per second (~10% slower, Default: 225.0°/sec).
     * Prevents high-torque servo acceleration from skipping ring gear teeth.
     */
    public static double TURRET_MAX_SPEED_DEG_PER_SEC = 225.0;

    private double currentTargetAngle = INITIAL_ANGLE_DEG;
    private double currentActualAngle = INITIAL_ANGLE_DEG;
    private long lastTimeNanos = System.nanoTime();

    public TurretSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        
        this.turretServo = hardwareMap.get(Servo.class, "turretServo");

        // Expand PWM range to 500µs - 2250µs
        if (turretServo instanceof ServoImplEx) {
            ((ServoImplEx) turretServo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        }

        // On initialization, command servo to 0° (straight forward center)
        setAngle(INITIAL_ANGLE_DEG);
        lastTimeNanos = System.nanoTime();
    }

    /**
     * Instantly re-zeros the turret mechanism to whatever physical angle it is currently at.
     * Maps the current physical servo position to 0° (center), resetting all manual and auto tracking.
     * Solves gear-skipping issues without needing to remove hardware/gears.
     */
    public void reZero() {
        if (turretServo != null) {
            SERVO_CENTER_POSITION = turretServo.getPosition();
        }
        currentActualAngle = INITIAL_ANGLE_DEG;
        currentTargetAngle = INITIAL_ANGLE_DEG;
    }

    /**
     * Commands the turret to point at a specific target angle.
     * Clamped strictly between MIN_ANGLE_DEG (-85°) and MAX_ANGLE_DEG (+85°).
     *
     * @param degrees The target angle in degrees (0° = straight forward).
     */
    public void setAngle(double degrees) {
        currentTargetAngle = Math.max(MIN_ANGLE_DEG, Math.min(MAX_ANGLE_DEG, degrees));
        updateServoPosition();
    }

    /**
     * Internal helper to calculate and output the PWM position to the servo.
     * Maps 0° (center) to SERVO_CENTER_POSITION.
     * Smoothly steps actual angle at maximum TURRET_MAX_SPEED_DEG_PER_SEC to prevent gear teeth skipping.
     */
    private void updateServoPosition() {
        long nowNanos = System.nanoTime();
        double rawDt = (nowNanos - lastTimeNanos) / 1e9;
        double dt = (rawDt <= 0 || rawDt > 0.2) ? 0.02 : rawDt;
        lastTimeNanos = nowNanos;

        // Smoothly step actual angle toward target angle at maximum TURRET_MAX_SPEED_DEG_PER_SEC
        double maxStep = Math.max(10.0, TURRET_MAX_SPEED_DEG_PER_SEC) * dt;
        double angleError = currentTargetAngle - currentActualAngle;
        if (Math.abs(angleError) <= maxStep) {
            currentActualAngle = currentTargetAngle;
        } else {
            currentActualAngle += Math.signum(angleError) * maxStep;
        }

        if (turretServo instanceof ServoImplEx) {
            ((ServoImplEx) turretServo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        }

        // Degrees relative to center (0°)
        double deltaTurretDeg = currentActualAngle - INITIAL_ANGLE_DEG;

        // Account for gear ratio
        double deltaServoDeg = deltaTurretDeg * TURRET_GEAR_RATIO;

        if (INVERT_SERVO) {
            deltaServoDeg = -deltaServoDeg;
        }

        // Add offset relative to SERVO_CENTER_POSITION
        double servoPos = SERVO_CENTER_POSITION + (deltaServoDeg / SERVO_PHYSICAL_RANGE_DEG);

        turretServo.setPosition(Math.max(0.0, Math.min(1.0, servoPos)));
    }

    /**
     * @return The current target angle in degrees.
     */
    public double getCurrentAngle() {
        return currentTargetAngle;
    }

    @Override
    public void periodic() {
        updateServoPosition();

        if (telemetry != null) {
            telemetry.addData("Turret Mode", "Standard Position Servo PWM");
            telemetry.addData("Turret Target Angle (deg)", "%.1f", currentTargetAngle);
            telemetry.addData("Turret Servo Position", "%.3f", turretServo.getPosition());
        }
    }
}

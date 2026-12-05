package Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorGroup;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Locale;

/**
 * TurretShooterSubsystem — Controls the dual-motor flywheel shooter mechanism.
 * Uses FTCLib's {@link MotorGroup} to join both shooter motors into a unified,
 * synchronized motor group to prevent motor fighting and eliminate mechanical vibrations.
 *
 * <h3>Hardware Configuration</h3>
 * <ul>
 *   <li>{@code shooterMotor1} — Primary flywheel motor ("shooterMotor1" or fallback "shooterMotor").</li>
 *   <li>{@code shooterMotor2} — Secondary flywheel motor ("shooterMotor2") on opposite end of shaft.</li>
 *   <li>{@code shooterMotorGroup} — Joined FTCLib MotorGroup holding both motors.</li>
 * </ul>
 */
@Configurable
public class TurretShooterSubsystem extends SubsystemBase {

    // ── Constants ─────────────────────────────────────────────────────────────
    public static final double MOTOR_MAX_RPM         = 6000.0;
    public static final double ENCODER_TICKS_PER_REV = 28.0;
    public static final double RPM_TOLERANCE         = 50.0;

    // ── Motor Directions ──────────────────────────────────────────────────────
    // Motor 2 is physically mounted on the opposite end of the shaft, so it MUST be REVERSED in software.
    public static DcMotorSimple.Direction MOTOR_1_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction MOTOR_2_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ── PID & Feedforward Coefficients ───────────────────────────────────────
    // Reset to 0.0 for fresh PID/Feedforward tuning session
    public static double kP   = 0.0;  // Proportional gain
    public static double kI   = 0.0;  // Integral gain
    public static double kD   = 0.0;  // Derivative gain
    public static double maxI = 0.08; // Integral anti-windup clamp

    // ── Rapid Post-Shot Recovery / Bang-Bang Boost ───────────────────────────
    /** Enable full-power acceleration boost during spin-up and post-shot recovery. (Disabled for clean PID tuning) */
    public static boolean useRecoveryBoost      = false;
    /** RPM drop threshold below target to activate max-power recovery boost (80 RPM drop). */
    public static double recoveryThresholdRPM   = 80.0;
    /** Motor power (0.0 to 1.0) applied during fast recovery boost. */
    public static double recoveryPower          = 1.0;

    // ── Feedforward Coefficients (normalized 0.0 to 1.0 power) ────────────────
    public static double kS = 0.0; // Static friction feedforward
    public static double kV = 0.0; // Velocity feedforward
    public static double kA = 0.0; // Acceleration constant

    // ── Dual-Motor Active Cross-Coupling Equalizer Gain ──────────────────────
    /** Proportional gain to dynamically equalize Motor 1 and Motor 2 RPMs. */
    public static double MOTOR_SYNC_KP = 0.00015;

    // ── Individual Motor Power Scaling Multipliers ────────────────────────────
    /** Power scaling multiplier for Motor 1 (Default: 1.0). Tune in Panels to balance side-to-side spin. */
    public static double MOTOR_1_SCALAR = 1.0;
    /** Power scaling multiplier for Motor 2 (Default: 1.0). Boost Motor 2 (e.g., 1.03-1.08) if Motor 2 is slower and causing shots to curve. */
    public static double MOTOR_2_SCALAR = 1.0;

    // ── Velocity Low-Pass Filter (EMA Alpha) ──────────────────────────────────
    /** Alpha filter gain for measured encoder velocity smoothing (0.1 = heavy filter, 1.0 = raw). */
    public static double VELOCITY_EMA_ALPHA     = 0.70;

    // ── Shooting Speed Values (Ticks per second) ─────────────────────────────
    public static double outtakeVelocityShort = 1843.33; // 3950 RPM starting target (3950/60 * 28 = 1843.33 ticks/sec; 1843 ticks/sec = 3949.29 RPM)
    public static double outtakeVelocityLong  = 2800.0;  // 6000 RPM max target

    public static double shotSpeedMin       = 0.0;
    public static double shotSpeedMax       = 3500.0; // ~7500 RPM max ticks/sec

    // ── Shooter State ─────────────────────────────────────────────────────────
    public enum ShooterState {
        IDLE,
        SPINNING_UP,
        AT_SPEED
    }

    // ── Hardware & State ──────────────────────────────────────────────────────
    private final DcMotorEx shooterMotor1;
    private final DcMotorEx shooterMotor2;
    private final MotorGroup shooterMotorGroup;
    private final Telemetry telemetry;

    private ShooterState state = ShooterState.IDLE;
    private double targetVelocity = 0.0;  // Ticks per second
    private double currentVelocity = 0.0; // Ticks per second
    private double motor1Velocity = 0.0;  // Ticks per second
    private double motor2Velocity = 0.0;  // Ticks per second
    private double motor1RPM = 0.0;
    private double motor2RPM = 0.0;

    private double integralSum = 0.0;
    private double lastError = 0.0;
    private long lastTimeNanos = System.nanoTime();
    private boolean isSpinning = true;
    private boolean isRecoveryActive = false;

    public TurretShooterSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this(hardwareMap, telemetry, "shooterMotor1", "shooterMotor2");
    }

    public TurretShooterSubsystem(HardwareMap hardwareMap, Telemetry telemetry, String motor1Name, String motor2Name) {
        this.telemetry = telemetry;

        // Try primary motor1Name (fallback to legacy "shooterMotor" if "shooterMotor1" is absent)
        DcMotorEx m1 = null;
        String m1HardwareName = motor1Name;
        try {
            m1 = hardwareMap.get(DcMotorEx.class, motor1Name);
        } catch (Exception e) {
            try {
                m1 = hardwareMap.get(DcMotorEx.class, "shooterMotor");
                m1HardwareName = "shooterMotor";
            } catch (Exception ignored) {}
        }
        this.shooterMotor1 = m1;

        // Try motor2Name ("shooterMotor2")
        DcMotorEx m2 = null;
        try {
            m2 = hardwareMap.get(DcMotorEx.class, motor2Name);
        } catch (Exception ignored) {}
        this.shooterMotor2 = m2;

        // Configure Motor 1 hardware
        if (shooterMotor1 != null) {
            shooterMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooterMotor1.setDirection(MOTOR_1_DIRECTION);
            shooterMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Configure Motor 2 hardware
        if (shooterMotor2 != null) {
            shooterMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooterMotor2.setDirection(MOTOR_2_DIRECTION);
            shooterMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Join both motors into an FTCLib MotorGroup for synchronized control
        Motor ftcMotor1 = (shooterMotor1 != null) ? new Motor(hardwareMap, m1HardwareName) : null;
        Motor ftcMotor2 = (shooterMotor2 != null) ? new Motor(hardwareMap, motor2Name) : null;

        if (ftcMotor1 != null && ftcMotor2 != null) {
            ftcMotor1.setInverted(MOTOR_1_DIRECTION == DcMotorSimple.Direction.REVERSE);
            ftcMotor2.setInverted(MOTOR_2_DIRECTION == DcMotorSimple.Direction.REVERSE);
            shooterMotorGroup = new MotorGroup(ftcMotor1, ftcMotor2);
            shooterMotorGroup.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        } else if (ftcMotor1 != null) {
            ftcMotor1.setInverted(MOTOR_1_DIRECTION == DcMotorSimple.Direction.REVERSE);
            shooterMotorGroup = new MotorGroup(ftcMotor1);
            shooterMotorGroup.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        } else if (ftcMotor2 != null) {
            ftcMotor2.setInverted(MOTOR_2_DIRECTION == DcMotorSimple.Direction.REVERSE);
            shooterMotorGroup = new MotorGroup(ftcMotor2);
            shooterMotorGroup.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        } else {
            shooterMotorGroup = null;
        }

        lastTimeNanos = System.nanoTime();
    }

    // ───────────────────────────── Speed Control ──────────────────────────────

    public void setTargetVelocity(double ticksPerSecond) {
        this.targetVelocity = Math.max(shotSpeedMin, Math.min(shotSpeedMax, ticksPerSecond));
        this.isSpinning = (targetVelocity > 0);
        if (!isSpinning) {
            integralSum = 0.0;
            lastError = 0.0;
            state = ShooterState.IDLE;
        }
    }

    public void setTargetRPM(double targetRPM) {
        double ticksPerSecond = (targetRPM / 60.0) * ENCODER_TICKS_PER_REV;
        setTargetVelocity(ticksPerSecond);
    }

    public void spinUpShort() {
        setTargetVelocity(outtakeVelocityShort);
    }

    public void spinUpLong() {
        setTargetVelocity(outtakeVelocityLong);
    }

    /**
     * Spin up proportionally based on trigger input (0.0 to 1.0).
     */
    public void spinWithTrigger(double triggerVal) {
        if (triggerVal < 0.05) {
            stop();
            return;
        }
        double target = outtakeVelocityShort + (triggerVal * (outtakeVelocityLong - outtakeVelocityShort));
        setTargetVelocity(target);
    }

    public void stop() {
        this.targetVelocity = 0.0;
        this.isSpinning = false;
        this.integralSum = 0.0;
        this.lastError = 0.0;
        this.isRecoveryActive = false;
        this.state = ShooterState.IDLE;
        setMotorPower(0.0);
    }

    /**
     * Set motor powers with active cross-coupling RPM balance correction
     * so Motor 1 and Motor 2 run at the exact same RPM.
     */
    private void setMotorPower(double basePower) {
        if (!isSpinning || basePower <= 0.0) {
            if (shooterMotorGroup != null) shooterMotorGroup.set(0.0);
            if (shooterMotor1 != null) shooterMotor1.setPower(0.0);
            if (shooterMotor2 != null) shooterMotor2.setPower(0.0);
            return;
        }

        // Active cross-coupling RPM equalizer calculation
        double syncCorrection = 0.0;
        if (shooterMotor1 != null && shooterMotor2 != null && Math.abs(basePower) > 0.05) {
            double rpmErrorDiff = motor1RPM - motor2RPM; // >0 means M1 faster than M2
            syncCorrection = MOTOR_SYNC_KP * rpmErrorDiff;
        }

        double m1Power = Math.max(-1.0, Math.min(1.0, (basePower - syncCorrection) * MOTOR_1_SCALAR));
        double m2Power = Math.max(-1.0, Math.min(1.0, (basePower + syncCorrection) * MOTOR_2_SCALAR));

        if (shooterMotor1 != null) shooterMotor1.setPower(m1Power);
        if (shooterMotor2 != null) shooterMotor2.setPower(m2Power);
    }

    // ───────────────────────────── Accessors & Encoder Readers ────────────────

    public boolean isSpinning() {
        return isSpinning;
    }

    public boolean isRecoveryActive() {
        return isRecoveryActive;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getTargetRPM() {
        return (targetVelocity / ENCODER_TICKS_PER_REV) * 60.0;
    }

    public double getCurrentRPM() {
        if (shooterMotor1 != null && shooterMotor2 != null) {
            return (motor1RPM + motor2RPM) / 2.0;
        } else if (shooterMotor1 != null) {
            return motor1RPM;
        } else if (shooterMotor2 != null) {
            return motor2RPM;
        }
        return (currentVelocity / ENCODER_TICKS_PER_REV) * 60.0;
    }

    public double getMotor1RPM() {
        return motor1RPM;
    }

    public double getMotor2RPM() {
        return motor2RPM;
    }

    public double getRPMDelta() {
        return Math.abs(motor1RPM - motor2RPM);
    }

    public double getVelocityTicksPerSec() {
        return currentVelocity;
    }

    public int getRawEncoderPosition() {
        if (shooterMotor1 != null) return shooterMotor1.getCurrentPosition();
        if (shooterMotor2 != null) return shooterMotor2.getCurrentPosition();
        return 0;
    }

    public double getAngularVelocityDegPerSec() {
        if (shooterMotor1 != null) return shooterMotor1.getVelocity(AngleUnit.DEGREES);
        if (shooterMotor2 != null) return shooterMotor2.getVelocity(AngleUnit.DEGREES);
        return 0.0;
    }

    public double getMotor1Power() {
        return (shooterMotor1 != null) ? shooterMotor1.getPower() : 0.0;
    }

    public double getMotor2Power() {
        return (shooterMotor2 != null) ? shooterMotor2.getPower() : 0.0;
    }

    public double getMotorPower() {
        return getMotor1Power();
    }

    public ShooterState getState() {
        return state;
    }

    public boolean isAtTargetSpeed() {
        return isSpinning && Math.abs(getTargetRPM() - getCurrentRPM()) <= RPM_TOLERANCE;
    }

    // ───────────────────────────── Background Automation ──────────────────────

    @Override
    public void periodic() {
        if (shooterMotor1 == null && shooterMotor2 == null) return;

        long nowNanos = System.nanoTime();
        double rawDt = (nowNanos - lastTimeNanos) / 1e9;
        double dt = (rawDt <= 0 || rawDt > 0.2) ? 0.02 : rawDt;
        lastTimeNanos = nowNanos;

        if (!isSpinning || targetVelocity <= 0) {
            setMotorPower(0.0);
            integralSum = 0.0;
            lastError = 0.0;
            isRecoveryActive = false;
            state = ShooterState.IDLE;
            motor1Velocity = 0.0;
            motor2Velocity = 0.0;
            motor1RPM = 0.0;
            motor2RPM = 0.0;
            currentVelocity = 0.0;
        } else {
            // Read raw motor encoder velocities (ticks/second) from both motors
            if (shooterMotor1 != null) {
                try {
                    motor1Velocity = shooterMotor1.getVelocity();
                    motor1RPM = (motor1Velocity / ENCODER_TICKS_PER_REV) * 60.0;
                } catch (Exception e) {
                    motor1Velocity = 0.0;
                    motor1RPM = 0.0;
                }
            }
            if (shooterMotor2 != null) {
                try {
                    motor2Velocity = shooterMotor2.getVelocity();
                    motor2RPM = (motor2Velocity / ENCODER_TICKS_PER_REV) * 60.0;
                } catch (Exception e) {
                    motor2Velocity = 0.0;
                    motor2RPM = 0.0;
                }
            }

            double rawVelocity;
            if (shooterMotor1 != null && shooterMotor2 != null) {
                rawVelocity = (motor1Velocity + motor2Velocity) / 2.0;
            } else if (shooterMotor1 != null) {
                rawVelocity = motor1Velocity;
            } else {
                rawVelocity = motor2Velocity;
            }

            // Exponential Moving Average (EMA) low-pass filter to smooth encoder sampling noise
            if (currentVelocity == 0.0) {
                currentVelocity = rawVelocity;
            } else {
                double alpha = Math.max(0.05, Math.min(1.0, VELOCITY_EMA_ALPHA));
                currentVelocity = (alpha * rawVelocity) + ((1.0 - alpha) * currentVelocity);
            }

            double currentRPM = getCurrentRPM();
            double targetRPM  = getTargetRPM();
            double rpmError   = targetRPM - currentRPM;

            if (Math.abs(rpmError) <= RPM_TOLERANCE) {
                state = ShooterState.AT_SPEED;
            } else {
                state = ShooterState.SPINNING_UP;
            }

            // Rapid Post-Shot Recovery / Bang-Bang Boost Check:
            isRecoveryActive = useRecoveryBoost && (rpmError > recoveryThresholdRPM);

            double power;
            if (isRecoveryActive) {
                power = Math.signum(targetVelocity) * recoveryPower;
                lastError = targetVelocity - currentVelocity;
            } else {
                // Standard PID error calculation (in ticks/sec)
                double error = targetVelocity - currentVelocity;

                integralSum += error * dt;
                if (kI > 0) {
                    double maxIntegralTerm = maxI / kI;
                    integralSum = Math.max(-maxIntegralTerm, Math.min(maxIntegralTerm, integralSum));
                }

                double derivative = (error - lastError) / dt;
                lastError = error;

                double pidOutput = (kP * error) + (kI * integralSum) + (kD * derivative);
                double feedForward = (kS * Math.signum(targetVelocity)) + (kV * targetVelocity);

                double unclampedPower = pidOutput + feedForward;
                power = Math.max(-1.0, Math.min(1.0, unclampedPower));

                if (Double.isNaN(power)) {
                    power = 0.0;
                }
            }

            // Command synchronized power to joined motor group
            setMotorPower(power);
        }

        if (telemetry != null) {
            telemetry.addData("Shooter Group Active", (shooterMotorGroup != null));
            telemetry.addData("Shooter M1 Found", (shooterMotor1 != null));
            telemetry.addData("Shooter M2 Found", (shooterMotor2 != null));
            telemetry.addData("Shooter State", state);
            telemetry.addData("Shooter Target RPM", getTargetRPM());
            telemetry.addData("Shooter M1 RPM", String.format(Locale.US, "%.0f RPM (Power: %.2f)", motor1RPM, getMotor1Power()));
            telemetry.addData("Shooter M2 RPM", String.format(Locale.US, "%.0f RPM (Power: %.2f)", motor2RPM, getMotor2Power()));
            telemetry.addData("Shooter Motor Scalars", String.format(Locale.US, "M1: %.2fx | M2: %.2fx", MOTOR_1_SCALAR, MOTOR_2_SCALAR));
            telemetry.addData("Shooter M1/M2 Delta", String.format(Locale.US, "%.0f RPM", getRPMDelta()));
            if (shooterMotor1 != null && shooterMotor2 != null) {
                if (motor1RPM * motor2RPM < -100) {
                    telemetry.addLine("⚠️ WARNING: MOTORS FIGHTING! (Opposite rotation directions)");
                } else if (getRPMDelta() > 300 && isSpinning) {
                    telemetry.addLine("⚠️ WARNING: HIGH M1/M2 RPM DELTA! (Check shaft coupling)");
                }
            }
        }
    }
}

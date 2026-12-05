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

    // ── PID & Feedforward Coefficients (Motor 1) ─────────────────────────────
    // Calibrated tuned values from empirical testing
    public static double kP1 = 0.0006;  // Motor 1 Proportional gain
    public static double kI1 = 0.00005; // Motor 1 Integral gain
    public static double kD1 = 0.00011; // Motor 1 Derivative gain
    public static double kS1 = 0.066;   // Motor 1 Static friction feedforward
    public static double kV1 = 0.00026; // Motor 1 Velocity feedforward

    // ── PID & Feedforward Coefficients (Motor 2) ─────────────────────────────
    public static double kP2 = 0.0007;  // Motor 2 Proportional gain
    public static double kI2 = 0.00006; // Motor 2 Integral gain
    public static double kD2 = 0.00012; // Motor 2 Derivative gain
    public static double kS2 = 0.065;   // Motor 2 Static friction feedforward
    public static double kV2 = 0.00027; // Motor 2 Velocity feedforward

    public static double maxI = 0.08;   // Shared integral anti-windup clamp

    // ── Rapid Post-Shot Recovery / Bang-Bang Boost ───────────────────────────
    /** Enable full-power acceleration boost during spin-up and post-shot recovery. */
    public static boolean useRecoveryBoost      = true;
    /** RPM drop threshold below target to activate max-power recovery boost (80 RPM drop). */
    public static double recoveryThresholdRPM   = 80.0;
    /** Motor power (0.0 to 1.0) applied during fast recovery boost. */
    public static double recoveryPower          = 1.0;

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
    public static double outtakeVelocityShort = 1866.67; // 4000 RPM starting target (4000/60 * 28 = 1866.67 ticks/sec)
    public static double outtakeVelocityLong  = 1913.33; // 4100 RPM max field-edge target (4100/60 * 28 = 1913.33 ticks/sec)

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

    /** Per-motor EMA velocity and PID state. */
    private static class MotorPidState {
        double filteredVelocity = 0.0;
        double integralSum = 0.0;
        double lastError = 0.0;

        void reset() {
            filteredVelocity = 0.0;
            integralSum = 0.0;
            lastError = 0.0;
        }
    }

    private final MotorPidState pidState1 = new MotorPidState();
    private final MotorPidState pidState2 = new MotorPidState();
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
            pidState1.reset();
            pidState2.reset();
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
        this.pidState1.reset();
        this.pidState2.reset();
        this.isRecoveryActive = false;
        this.state = ShooterState.IDLE;
        setMotorPowers(0.0, 0.0);
    }

    /**
     * Set independent motor powers with active cross-coupling RPM balance correction
     * so Motor 1 and Motor 2 run at the exact same RPM.
     */
    private void setMotorPowers(double m1BasePower, double m2BasePower) {
        if (!isSpinning || (m1BasePower <= 0.0 && m2BasePower <= 0.0)) {
            if (shooterMotorGroup != null) shooterMotorGroup.set(0.0);
            if (shooterMotor1 != null) shooterMotor1.setPower(0.0);
            if (shooterMotor2 != null) shooterMotor2.setPower(0.0);
            return;
        }

        // Active cross-coupling RPM equalizer calculation (only when both motors are driven)
        double syncCorrection = 0.0;
        if (shooterMotor1 != null && shooterMotor2 != null
                && m1BasePower > 0.05 && m2BasePower > 0.05) {
            double rpmErrorDiff = motor1RPM - motor2RPM; // >0 means M1 faster than M2
            syncCorrection = MOTOR_SYNC_KP * rpmErrorDiff;
        }

        double m1Power = (m1BasePower > 0.0)
                ? Math.max(0.0, Math.min(1.0, (m1BasePower - syncCorrection) * MOTOR_1_SCALAR))
                : 0.0;
        double m2Power = (m2BasePower > 0.0)
                ? Math.max(0.0, Math.min(1.0, (m2BasePower + syncCorrection) * MOTOR_2_SCALAR))
                : 0.0;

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

    /**
     * Smooths raw encoder velocity with the configured EMA filter and stores it on {@code pidState}.
     */
    private double updateFilteredVelocity(double rawVelocity, MotorPidState pidState) {
        if (pidState.filteredVelocity == 0.0) {
            pidState.filteredVelocity = rawVelocity;
        } else {
            double alpha = Math.max(0.05, Math.min(1.0, VELOCITY_EMA_ALPHA));
            pidState.filteredVelocity = (alpha * rawVelocity) + ((1.0 - alpha) * pidState.filteredVelocity);
        }
        return pidState.filteredVelocity;
    }

    /**
     * Computes clamped motor power [0.0, 1.0] for one motor using its own PID + SV feedforward gains.
     */
    private double computeMotorPower(
            MotorPidState pidState,
            double kP, double kI, double kD, double kS, double kV,
            double dt) {
        double error = targetVelocity - pidState.filteredVelocity;

        pidState.integralSum += error * dt;
        if (kI > 0) {
            double maxIntegralTerm = maxI / kI;
            pidState.integralSum = Math.max(-maxIntegralTerm, Math.min(maxIntegralTerm, pidState.integralSum));
        } else {
            pidState.integralSum = 0.0;
        }

        double derivative = (error - pidState.lastError) / dt;
        pidState.lastError = error;

        double pidOutput = (kP * error) + (kI * pidState.integralSum) + (kD * derivative);
        double feedForward = (kS * Math.signum(targetVelocity)) + (kV * targetVelocity);

        double power = Math.max(-1.0, Math.min(1.0, pidOutput + feedForward));
        return Double.isNaN(power) ? 0.0 : power;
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
            setMotorPowers(0.0, 0.0);
            pidState1.reset();
            pidState2.reset();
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

            double filtered1 = (shooterMotor1 != null) ? updateFilteredVelocity(motor1Velocity, pidState1) : 0.0;
            double filtered2 = (shooterMotor2 != null) ? updateFilteredVelocity(motor2Velocity, pidState2) : 0.0;

            if (shooterMotor1 != null && shooterMotor2 != null) {
                currentVelocity = (filtered1 + filtered2) / 2.0;
            } else if (shooterMotor1 != null) {
                currentVelocity = filtered1;
            } else {
                currentVelocity = filtered2;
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

            double m1Power = 0.0;
            double m2Power = 0.0;
            if (isRecoveryActive) {
                double boostPower = Math.signum(targetVelocity) * recoveryPower;
                if (shooterMotor1 != null) {
                    m1Power = boostPower;
                    pidState1.lastError = targetVelocity - pidState1.filteredVelocity;
                }
                if (shooterMotor2 != null) {
                    m2Power = boostPower;
                    pidState2.lastError = targetVelocity - pidState2.filteredVelocity;
                }
            } else {
                if (shooterMotor1 != null) {
                    m1Power = computeMotorPower(pidState1, kP1, kI1, kD1, kS1, kV1, dt);
                }
                if (shooterMotor2 != null) {
                    m2Power = computeMotorPower(pidState2, kP2, kI2, kD2, kS2, kV2, dt);
                }
            }

            // Command independent PIDSV powers with optional cross-coupling RPM equalizer
            setMotorPowers(m1Power, m2Power);
        }

        if (telemetry != null) {
            double targetRPM = getTargetRPM();
            double m1Error = targetRPM - motor1RPM;
            double m2Error = targetRPM - motor2RPM;

            telemetry.addData("Shooter Group Active", (shooterMotorGroup != null));
            telemetry.addData("Shooter M1 Found", (shooterMotor1 != null));
            telemetry.addData("Shooter M2 Found", (shooterMotor2 != null));
            telemetry.addData("Shooter State", state);
            telemetry.addData("Shooter Target RPM", targetRPM);
            telemetry.addData("Shooter M1 RPM", String.format(Locale.US, "%.0f RPM (Err: %+.0f | Pwr: %.2f)", motor1RPM, m1Error, getMotor1Power()));
            telemetry.addData("Shooter M2 RPM", String.format(Locale.US, "%.0f RPM (Err: %+.0f | Pwr: %.2f)", motor2RPM, m2Error, getMotor2Power()));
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

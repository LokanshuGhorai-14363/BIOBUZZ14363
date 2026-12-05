package Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import Subsystems.VisionSubsystem.Alliance;
import util.HiveGoalTracker;

/**
 * DriveSubsystem — High-speed Mecanum drive matching BasicFieldCentricTeleOp performance.
 *
 * <p>Drivetrain motors are driven directly with RUN_WITHOUT_ENCODER and BRAKE mode using
 * fast kinematic math for maximum speed and zero lag. Pose tracking reads the goBILDA
 * Pinpoint directly (no Pedro Follower; Pedro is only used in auton).</p>
 */
@Configurable
public class DriveSubsystem extends SubsystemBase {

    // Pinpoint setup — keep in sync with Constants.localizerConfig
    private static final double X_POD_OFFSET_IN = 7.340251892570436;
    private static final double Y_POD_OFFSET_IN = 2.6424675288162836;

    private final GoBildaPinpointDriver pinpoint;
    private final Telemetry telemetry;
    private Pose currentPose = new Pose(0, 0, 0);

    private final DcMotorEx leftFront;
    private final DcMotorEx rightFront;
    private final DcMotorEx leftRear;
    private final DcMotorEx rightRear;

    // Drivetrain motor power scalars to compensate for build tolerances & weight distribution
    public static double LEFT_FRONT_SCALAR  = 1.1;
    public static double RIGHT_FRONT_SCALAR = 1.0;
    public static double LEFT_REAR_SCALAR   = 1.1;
    public static double RIGHT_REAR_SCALAR  = 1.0;

    /** Steering Trim Offset (degrees): Corrects joystick/chassis bias so pushing stick straight moves 100% straight. */
    public static double STEER_TRIM_DEG     = 0.0;

    // Active Robot Brake / Anti-Push Hold Configurable Parameters
    public static boolean ACTIVE_BRAKE_DEFAULT = true;
    public static double BRAKE_kP              = 0.09; // Proportional power gain for displacement resistance
    public static double BRAKE_kP_HEADING      = 1.50; // Proportional power gain for rotational resistance
    public static double BRAKE_DEADZONE        = 0.15; // Inches displacement before active push resistance kicks in

    private boolean activeBrakeEnabled = ACTIVE_BRAKE_DEFAULT;
    private boolean isBrakeHolding     = false;
    private Pose brakeHoldPose         = null;

    private Alliance currentAlliance = Alliance.RED;

    /**
     * @param hardwareMap the robot's HardwareMap
     * @param telemetry   driver-station telemetry for debug output
     */
    public DriveSubsystem(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        leftFront  = hardwareMap.get(DcMotorEx.class, "leftFront");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        leftRear   = hardwareMap.get(DcMotorEx.class, "leftRear");
        rightRear  = hardwareMap.get(DcMotorEx.class, "rightRear");

        // Motor directions matching BasicFieldCentricTeleOp
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);
        rightRear.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx motor : new DcMotorEx[]{leftFront, rightFront, leftRear, rightRear}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU(); // robot must be still
        setPose(new Pose(0, 0, 0));
    }

    /**
     * Toggles active robot brake / anti-push hold ON/OFF (called by Co-Driver B button).
     */
    public void toggleActiveBrake() {
        this.activeBrakeEnabled = !this.activeBrakeEnabled;
        if (!this.activeBrakeEnabled) {
            isBrakeHolding = false;
            brakeHoldPose = null;
        }
    }

    public boolean isActiveBrakeEnabled() {
        return activeBrakeEnabled;
    }

    public void setActiveBrakeEnabled(boolean enabled) {
        this.activeBrakeEnabled = enabled;
        if (!enabled) {
            isBrakeHolding = false;
            brakeHoldPose = null;
        }
    }

    /**
     * Rotates joystick translation inputs by STEER_TRIM_DEG to counteract chassis drift/bias.
     */
    private double[] applySteerTrim(double forward, double strafe) {
        if (STEER_TRIM_DEG == 0.0 || (forward == 0.0 && strafe == 0.0)) {
            return new double[]{forward, strafe};
        }
        double trimRad = Math.toRadians(-STEER_TRIM_DEG);
        double cosTrim = Math.cos(trimRad);
        double sinTrim = Math.sin(trimRad);
        double trimmedForward = forward * cosTrim - strafe * sinTrim;
        double trimmedStrafe  = forward * sinTrim + strafe * cosTrim;
        return new double[]{trimmedForward, trimmedStrafe};
    }

    /**
     * Configures the active Alliance for field-centric orientation perspective.
     *
     * @param alliance RED or BLUE
     */
    public void setAlliance(Alliance alliance) {
        this.currentAlliance = alliance;
    }

    /**
     * Direct robot-centric mecanum drive with steering trim applied and active anti-push brake.
     *
     * @param forward  robot forward power (+1 = forward)
     * @param strafe   robot strafe power (+1 = strafe left)
     * @param rotation robot rotation power (+1 = turn CCW)
     */
    public void drive(double forward, double strafe, double rotation) {
        boolean driverInputActive = Math.abs(forward) > 0.03 || Math.abs(strafe) > 0.03 || Math.abs(rotation) > 0.03;

        if (driverInputActive || !activeBrakeEnabled) {
            isBrakeHolding = false;
            brakeHoldPose = null;
            double[] trimmed = applySteerTrim(forward, strafe);
            driveMotors(trimmed[0], trimmed[1], rotation);
        } else {
            applyActiveBrakeHold();
        }
    }

    /**
     * Field-centric mecanum drive calibrated for driver station position (0, 72) facing opposite wall at X = 144,
     * with active anti-push robot brake hold when joysticks are idle.
     *
     * @param forward  driver forward input (+1 = push away from driver towards X = 144)
     * @param strafe   driver strafe input (+1 = driver left towards Y = 144)
     * @param rotation driver rotation input (+1 = turn CCW)
     */
    public void driveFieldCentric(double forward, double strafe, double rotation) {
        boolean driverInputActive = Math.abs(forward) > 0.03 || Math.abs(strafe) > 0.03 || Math.abs(rotation) > 0.03;

        if (driverInputActive || !activeBrakeEnabled) {
            isBrakeHolding = false;
            brakeHoldPose = null;

            double[] trimmed = applySteerTrim(forward, strafe);
            double fwd = trimmed[0];
            double str = trimmed[1];

            double fieldX;
            double fieldY;

            if (currentAlliance == Alliance.RED) {
                fieldX = fwd;
                fieldY = str;
            } else {
                fieldX = -fwd;
                fieldY = -str;
            }

            double heading = getHeading();
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);

            // Transform field vector to robot local frame
            double robotX =  fieldX * cos + fieldY * sin;
            double robotY = -fieldX * sin + fieldY * cos;

            driveMotors(robotX, robotY, rotation);
        } else {
            applyActiveBrakeHold();
        }
    }

    /**
     * Actively resists external forces/pushes when joysticks are idle and active brake is enabled.
     */
    private void applyActiveBrakeHold() {
        if (!isBrakeHolding || brakeHoldPose == null) {
            brakeHoldPose = getPose();
            isBrakeHolding = true;
        }

        Pose pose = getPose();
        double dx = brakeHoldPose.x() - pose.x();
        double dy = brakeHoldPose.y() - pose.y();
        double dHeading = HiveGoalTracker.normalizeAngle(brakeHoldPose.heading() - pose.heading());

        double distErr = Math.hypot(dx, dy);

        if (distErr > BRAKE_DEADZONE || Math.abs(dHeading) > Math.toRadians(1.5)) {
            double fieldXResist = dx * BRAKE_kP;
            double fieldYResist = dy * BRAKE_kP;
            double rotResist    = dHeading * BRAKE_kP_HEADING;

            fieldXResist = Math.max(-0.75, Math.min(0.75, fieldXResist));
            fieldYResist = Math.max(-0.75, Math.min(0.75, fieldYResist));
            rotResist    = Math.max(-0.75, Math.min(0.75, rotResist));

            double heading = getHeading();
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);

            double robotX =  fieldXResist * cos + fieldYResist * sin;
            double robotY = -fieldXResist * sin + fieldYResist * cos;

            driveMotors(robotX, robotY, rotResist);
        } else {
            driveMotors(0, 0, 0);
        }
    }

    /**
     * Computes direct mecanum motor powers matching BasicFieldCentricTeleOp,
     * applying per-motor power scalars for drift compensation.
     */
    private void driveMotors(double robotX, double robotY, double rotation) {
        double fl = (robotX - robotY - rotation) * LEFT_FRONT_SCALAR;
        double fr = (robotX + robotY + rotation) * RIGHT_FRONT_SCALAR;
        double bl = (robotX + robotY - rotation) * LEFT_REAR_SCALAR;
        double br = (robotX - robotY + rotation) * RIGHT_REAR_SCALAR;

        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        fl /= max;
        fr /= max;
        bl /= max;
        br /= max;

        leftFront.setPower(fl);
        rightFront.setPower(fr);
        leftRear.setPower(bl);
        rightRear.setPower(br);
    }

    /**
     * Updates all drivetrain motor scaling coefficients to correct for drive drift.
     *
     * @param lf left-front power scalar (e.g. 0.95)
     * @param rf right-front power scalar (e.g. 1.0)
     * @param lr left-rear power scalar (e.g. 0.95)
     * @param rr right-rear power scalar (e.g. 1.0)
     */
    public void setMotorScalars(double lf, double rf, double lr, double rr) {
        LEFT_FRONT_SCALAR  = lf;
        RIGHT_FRONT_SCALAR = rf;
        LEFT_REAR_SCALAR   = lr;
        RIGHT_REAR_SCALAR  = rr;
    }

    /**
     * Returns the current robot heading in radians from the Pinpoint localizer.
     */
    public double getHeading() {
        return currentPose.heading();
    }

    /**
     * Resets the Pinpoint IMU heading reference to match starting alliance orientation (0° for Red, 180° for Blue).
     * Robot must be facing in its starting downfield orientation when pressed.
     */
    public void resetHeading() {
        pinpoint.update();
        // Facing downfield: Red faces +X (0°), Blue faces -X (180°)
        double heading = (currentAlliance == Alliance.RED) ? Math.toRadians(0.0) : Math.toRadians(180.0);
        setPose(new Pose(
                pinpoint.getPosX(DistanceUnit.INCH),
                pinpoint.getPosY(DistanceUnit.INCH),
                heading));
    }

    /**
     * Stops all drivetrain motion.
     */
    public void stop() {
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftRear.setPower(0);
        rightRear.setPower(0);
    }

    @Override
    public void periodic() {
        pinpoint.update();
        currentPose = new Pose(
                pinpoint.getPosX(DistanceUnit.INCH),
                pinpoint.getPosY(DistanceUnit.INCH),
                pinpoint.getHeading(AngleUnit.RADIANS));

        Pose pose = currentPose;
        if (telemetry != null) {
            telemetry.addData("Drive X", "%.2f", pose.x());
            telemetry.addData("Drive Y", "%.2f", pose.y());
            telemetry.addData("Drive Heading (°)", "%.2f", Math.toDegrees(pose.heading()));
            if (LEFT_FRONT_SCALAR != 1.0 || RIGHT_FRONT_SCALAR != 1.0 || LEFT_REAR_SCALAR != 1.0 || RIGHT_REAR_SCALAR != 1.0) {
                telemetry.addData("Motor Trim (LF,RF,LR,RR)", "%.2f, %.2f, %.2f, %.2f",
                        LEFT_FRONT_SCALAR, RIGHT_FRONT_SCALAR, LEFT_REAR_SCALAR, RIGHT_REAR_SCALAR);
            }
        }
    }

    public Pose getPose() {
        return currentPose;
    }

    public void setPose(Pose pose) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, pose.x(), pose.y(), AngleUnit.RADIANS, pose.heading()));
        currentPose = pose;
    }

    public void resumeTeleOp() {
        stop();
    }
}

package util;

import com.pedropathing.math.Pose;

/**
 * PoseStorage — Static container for passing autonomous end pose to TeleOp.
 */
public class PoseStorage {
    /** Final robot pose saved by Autonomous routine for TeleOp handoff (defaults to (7.413, 118.0, 180°)). */
    public static Pose currentPose = new Pose(7.413, 118.0, Math.toRadians(180.0));
}

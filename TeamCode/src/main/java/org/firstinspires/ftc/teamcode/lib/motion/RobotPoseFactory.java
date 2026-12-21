package org.firstinspires.ftc.teamcode.lib.motion;

import static org.firstinspires.ftc.teamcode.config.Constants.FIELD_SIZE_IN;
import static org.firstinspires.ftc.teamcode.config.Constants.ROBOT_LENGTH_IN;
import static org.firstinspires.ftc.teamcode.config.Constants.ROBOT_WIDTH_IN;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public class RobotPoseFactory {
    private final PoseFactory base;

    /** True if the last call to of() had to move the pose. Useful for telemetry. */
    public boolean lastWasClamped = false;

    public RobotPoseFactory(PoseFactory base) {
        this.base = base;
    }

    /** Robot pose, pulled back just enough that the footprint touches the wall instead of crossing it. */
    public Pose of(double x, double y, double heading) {
        Pose p = base.of(x, y, heading);
        double h = p.heading();
        double c = Math.abs(Math.cos(h)), s = Math.abs(Math.sin(h));

        // Half-extent of the rotated footprint along each field axis
        double halfX = c * ROBOT_LENGTH_IN / 2 + s * ROBOT_WIDTH_IN / 2;
        double halfY = s * ROBOT_LENGTH_IN / 2 + c * ROBOT_WIDTH_IN / 2;

        // Keep the robot's center far enough from each wall that its edge touches the wall
        double nx = clamp(p.x(), halfX, FIELD_SIZE_IN - halfX);
        double ny = clamp(p.y(), halfY, FIELD_SIZE_IN - halfY);

        lastWasClamped = Math.abs(nx - p.x()) > 1e-6 || Math.abs(ny - p.y()) > 1e-6;
        return new Pose(nx, ny, h);
    }

    /** A pose that is not a robot position (e.g. a Bezier control point): built the same way, never clamped. */
    public Pose raw(double x, double y, double heading) {
        return base.of(x, y, heading);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}

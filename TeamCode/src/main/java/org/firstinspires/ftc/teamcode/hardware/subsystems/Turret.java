package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import androidx.annotation.NonNull;

import com.arcrobotics.ftclib.controller.PIDController;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.telemetry.RobotTelemetry;

import java.util.function.Supplier;

@Configurable
public class Turret {
    // ---- Tune on the robot ----
    public static double kP = 0.002;
    public static double kD = 0.00015;
    public static double kS = 0.103;           // power needed to just start moving
    public static double kV = 0.0025;          // power per deg/s of target motion
    public static double TOLERANCE = 0.5;      // deg
    public static double VEL_DEADBAND = 5.0;   // deg/s, ignores odometry noise

    // ---- Check once (1 or -1): positive must mean counterclockwise seen from above ----
    public static double ENCODER_SIGN = 1.0;
    public static double SERVO_SIGN = 1.0;

    // ---- Turret axis relative to robot center, inches (0 if centered) ----
    public static double OFFSET_FORWARD = 0.0;
    public static double OFFSET_LEFT = 0.0;

    private static final double TICKS_PER_DEGREE = 8192.0 / 360.0 * (80.0 / 30.0);
    // 5 deg buffer inside the physical +/-180 hard stop
    private static final double MIN_ANGLE = -175.0, MAX_ANGLE = 175.0;

    private final CRServo servo1, servo2;
    private final DcMotorEx encoder;
    private final PIDController controller = new PIDController(kP, 0, kD);

    private double targetAngle, currentAngle;
    private double targetAngularVelocity = 0.0; // deg/s
    private boolean enabled = false;
    private boolean settled = false;

    public Turret(@NonNull HardwareMap hwmap) {
        this(hwmap, true);
    }

    /** resetEncoder: true only when the turret is physically centered (auto), false in TeleOp. */
    public Turret(@NonNull HardwareMap hwmap, boolean resetEncoder) {
        servo1 = hwmap.get(CRServo.class, HardwareConfig.hrot1);
        servo2 = hwmap.get(CRServo.class, HardwareConfig.hrot2);

        encoder = hwmap.get(DcMotorEx.class, HardwareConfig.RF);
        if (resetEncoder) encoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void update() {
        currentAngle = readAngle();
        double error = targetAngle - currentAngle;

        controller.setPID(kP, 0, kD);
        double pidPower = controller.calculate(currentAngle, targetAngle);

        // Ignore target motion when it is only noise, or when parked on a soft limit
        boolean atLimit = Math.abs(targetAngle) >= MAX_ANGLE - 1.0;
        double velocity = atLimit || Math.abs(targetAngularVelocity) < VEL_DEADBAND
                ? 0.0 : targetAngularVelocity;

        // Settle inside TOLERANCE, wake up again only past twice that
        settled = velocity == 0.0 && Math.abs(error) <= (settled ? 2 * TOLERANCE : TOLERANCE);

        double power = 0.0;
        if (!settled) {
            double ffPower = kV * velocity;
            double drive = kP * error + ffPower;            // no D, so D can't flip kS
            double ramp = Math.max(kP * TOLERANCE, 1e-6);   // full kS from TOLERANCE outward
            power = pidPower + ffPower + kS * Range.clip(drive / ramp, -1, 1);
        }

        // Hard safety cutoff at the limits
        if ((currentAngle >= MAX_ANGLE && power > 0) || (currentAngle <= MIN_ANGLE && power < 0)) {
            power = 0.0;
        }

        setServoPower(enabled ? Range.clip(power, -1, 1) : 0);
    }

    private double readAngle() {
        // cancel any direction the drivetrain sets on the shared RF port
        double motorSign = encoder.getDirection() == DcMotorSimple.Direction.REVERSE ? -1 : 1;
        return ENCODER_SIGN * motorSign * encoder.getCurrentPosition() / TICKS_PER_DEGREE;
    }

    /** Positive = counterclockwise. Bypasses the soft limits when called directly. */
    public void setServoPower(double power) {
        servo1.setPower(SERVO_SIGN * power);
        servo2.setPower(SERVO_SIGN * power);
    }

    public Command goToAngle(Supplier<Double> angle) {
        return infinite(() -> {
            targetAngularVelocity = 0.0;
            setTarget(angle.get());
        }).requiring(this);
    }

    public Command goToAngle(double angle) {
        return goToAngle(() -> angle);
    }

    public Command trackFieldPose(Supplier<Pose> target, Supplier<Pose> robot, Supplier<Velocity> velocity) {
        return infinite(() -> aim(target.get(), robot.get(), velocity.get(), 0.0)).requiring(this);
    }

    /**
     * Shoot-on-the-move tracking.
     * @param fieldVelocity field-frame velocity (follower.velocity())
     * @param projectileFlightTimeSec estimated time of flight to the target
     */
    public Command trackFieldPoseOnTheMove(Supplier<Pose> target, Supplier<Pose> robot,
                                           Supplier<Velocity> fieldVelocity,
                                           Supplier<Double> projectileFlightTimeSec) {
        return infinite(() -> aim(target.get(), robot.get(), fieldVelocity.get(),
                projectileFlightTimeSec.get())).requiring(this);
    }

    private void aim(Pose t, Pose r, Velocity v, double tof) {
        double cos = Math.cos(r.heading()), sin = Math.sin(r.heading());

        // turret axis position and velocity in field coordinates
        double ox = OFFSET_FORWARD * cos - OFFSET_LEFT * sin;
        double oy = OFFSET_FORWARD * sin + OFFSET_LEFT * cos;
        double vx = v.vx - v.omega * oy;
        double vy = v.vy + v.omega * ox;

        // vector from the turret to the lead point
        double dx = t.x() - vx * tof - (r.x() + ox);
        double dy = t.y() - vy * tof - (r.y() + oy);

        double angle = Math.atan2(dy, dx) - r.heading();
        setTarget(Math.toDegrees(AngleUnit.normalizeRadians(angle)));

        // how fast the target angle changes due to driving, minus robot spin
        double distSq = Math.max(dx * dx + dy * dy, 1.0);
        double drivingRate = (dy * vx - dx * vy) / distSq;
        targetAngularVelocity = Math.toDegrees(drivingRate - v.omega);
    }

    private void setTarget(double angle) {
        // Just crossed the back: stay on this side until the target is 10 deg past
        if (Math.abs(targetAngle) > 160 && Math.abs(angle) > 170 && angle * targetAngle < 0) {
            angle = Math.copySign(MAX_ANGLE, targetAngle);
        }
        targetAngle = Range.clip(angle, MIN_ANGLE, MAX_ANGLE);
        enabled = true;
    }

    public Command waitUntilReady(double tolerance) {
        return Command.build().setDone(() -> isAtTargetAngle(tolerance));
    }

    public Command waitUntilReady() {
        return Command.build().setDone(this::isAtTargetAngle);
    }

    public Command stop() {
        return instant(() -> {
            enabled = false;
            targetAngularVelocity = 0.0;
            setServoPower(0);
        }).requiring(this);
    }

    public double getCurrentAngle() { return currentAngle; }
    public double getTargetAngle() { return targetAngle; }
    public double getAngleError() { return Math.abs(targetAngle - currentAngle); }
    public boolean isAtTargetAngle(double tolerance) { return getAngleError() <= tolerance; }
    public boolean isAtTargetAngle() { return getAngleError() <= 2.0; }

    public void setupTelemetry(RobotTelemetry tel) {
        tel.add("Turret", "Current angle", () -> currentAngle);
        tel.add("Turret", "Target angle", () -> targetAngle);
        tel.add("Turret", "Target ang vel", () -> targetAngularVelocity);
        tel.add("Turret", "Servo power", servo1::getPower);

        tel.addAlert("TURRET NOT REACHING TARGET", 2.0,
                () -> !isAtTargetAngle());
    }
}
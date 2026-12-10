package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import androidx.annotation.NonNull;

import com.arcrobotics.ftclib.controller.PIDController;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.telemetry.RobotTelemetry;

import java.util.function.Supplier;

@Configurable
public class Turret {
    public static double kP = 0.002, kD = 0.00015, kS = 0.103;
    public static double TOLERANCE = 0.5; // deg

    private static final double TICKS_PER_DEGREE = 8192.0 / 360.0 * (80.0 / 30.0);
    private static final double MIN_ANGLE = -180, MAX_ANGLE = 180;

    private final CRServo servo1, servo2;
    private final DcMotorEx encoder;
    private final PIDController controller = new PIDController(kP, 0, kD);

    private double targetAngle, currentAngle;

    public Turret(@NonNull HardwareMap hwmap) {
        servo1 = hwmap.get(CRServo.class, HardwareConfig.hrot1);
        servo2 = hwmap.get(CRServo.class, HardwareConfig.hrot2);

        encoder = hwmap.get(DcMotorEx.class, HardwareConfig.RF);
        encoder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        encoder.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void update() {
        currentAngle = encoder.getCurrentPosition() / TICKS_PER_DEGREE;
        double error = targetAngle - currentAngle;

        controller.setPID(kP, 0, kD);
        double power = controller.calculate(currentAngle, targetAngle) + kS * Math.signum(error);

        if (Math.abs(error) < TOLERANCE) power = 0;

        setServoPower(Range.clip(power, -1, 1));
    }

    public void setServoPower(double power) {
        servo1.setPower(power);
        servo2.setPower(power);
    }

    public Command goToAngle(Supplier<Double> angle) {
        return infinite(() -> setTarget(angle.get())).requiring(this);
    }

    public Command goToAngle(double angle) {
        return goToAngle(() -> angle);
    }

    public Command trackFieldPose(Supplier<Pose> target, Supplier<Pose> robot) {
        return infinite(() -> {
            Pose t = target.get(), r = robot.get();
            double angle = Math.atan2(t.y() - r.y(), t.x() - r.x()) - r.heading();
            setTarget(Math.toDegrees(AngleUnit.normalizeRadians(angle)));
        }).requiring(this);
    }

    private void setTarget(double angle) {
        targetAngle = Range.clip(angle, MIN_ANGLE, MAX_ANGLE);
    }

    public Command waitUntilReady(double tolerance) {
        return Command.build().setDone(() -> isAtTargetAngle(tolerance));
    }

    public Command waitUntilReady() {
        return Command.build().setDone(this::isAtTargetAngle);
    }

    public Command stop() {
        return instant(() -> setServoPower(0)).requiring(this);
    }

    public double getCurrentAngle() {
        return currentAngle;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public double getAngleError() {
        return Math.abs(targetAngle - currentAngle);
    }

    public boolean isAtTargetAngle(double tolerance) {
        return getAngleError() <= tolerance;
    }

    public boolean isAtTargetAngle() {
        return getAngleError() <= 2.0;
    }

    public void setupTelemetry(RobotTelemetry tel) {
        tel.add("Turret", "Current angle", () -> currentAngle);
        tel.add("Turret", "Target angle", () -> targetAngle);
        tel.add("Turret", "Servo power", servo1::getPower);

        tel.addAlert("TURRET NOT REACHING TARGET", 2.0,
                () -> !isAtTargetAngle());
    }
}
package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import androidx.annotation.NonNull;

import com.arcrobotics.ftclib.controller.PIDController;
import com.arcrobotics.ftclib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.telemetry.RobotTelemetry;

import java.util.function.Supplier;

@Configurable
public class Shooter {

    private final DcMotorEx motor1, motor2;
    private final VoltageSensor voltageSensor;

    public static double ks = 0.017;
    public static double kv = 0.000445;
    public static double ka = 0;
    public static double kp = 0.001;
    public static double nominalVoltage = 12.0;

    private double targetVelocity = 0;
    private double currentVelocity = 0;
    private double voltage = 12.0;
    private double lastPower = 0;

    private volatile double boostPower = 0.0;

    private final PIDController controller;
    private SimpleMotorFeedforward feedforward;

    public Shooter(@NonNull HardwareMap hwmap) {
        motor1 = hwmap.get(DcMotorEx.class, HardwareConfig.launch1);
        motor2 = hwmap.get(DcMotorEx.class, HardwareConfig.launch2);

        voltageSensor = hwmap.voltageSensor.iterator().next();

        motor1.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor1.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        motor2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor2.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        motor1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        motor2.setDirection(DcMotorSimple.Direction.REVERSE);

        controller = new PIDController(kp, 0, 0);
        feedforward = new SimpleMotorFeedforward(ks, kv, ka);
    }

    public void refresh() {
        if (voltageSensor != null) {
            double v = voltageSensor.getVoltage();
            if (v > 1.0) {
                voltage = v;
            }
        }
        currentVelocity = motor1.getVelocity();
    }

    private void setMotorPower(double power) {
        lastPower = power;
        motor1.setPower(power);
        motor2.setPower(power);
    }

    public void update() {
        refresh();
        setMotorPower(calculateMotorPower());
    }

    private double calculateMotorPower() {
        controller.setPID(kp, 0, 0);
        feedforward = new SimpleMotorFeedforward(ks, kv, ka);


        double pidOutput = controller.calculate(currentVelocity, targetVelocity);
        double ffOutput = feedforward.calculate(targetVelocity);

        double totalPower = (pidOutput + ffOutput + boostPower) * (nominalVoltage / voltage);
        return Range.clip(totalPower, -1.0, 1.0);
    }


    public Command spin(Supplier<Double> targetVelocitySupplier) {
        return infinite(() -> {
            targetVelocity = targetVelocitySupplier.get();
        })
                .setEnd(endCondition -> halt())
                .requiring(this);
    }

    public Command waitUntilReady() {
        return Command.build().setDone(this::isAtTargetVelocity);
    }

    public Command stop(){
        return instant(this::halt).requiring(this);
    }

    public void halt() {
            targetVelocity = 0;
            setMotorPower(0);
            controller.reset();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public double getCurrentVelocity() {
        return currentVelocity;
    }

    public boolean isAtTargetVelocity(double error) {
        return targetVelocity > 0 && currentVelocity >= targetVelocity - error;
    }

    public boolean isAtTargetVelocity() {
        return targetVelocity > 0 && currentVelocity >= targetVelocity - 50;
    }

    public void setupTelemetry(RobotTelemetry tel) {
        tel.add("Shooter", "Target velocity", () -> targetVelocity);
        tel.add("Shooter", "Current velocity", () -> currentVelocity);
        tel.add("Shooter", "Error", () -> Math.abs(currentVelocity - targetVelocity));
        tel.add("Shooter", "Voltage", () -> voltage);
        tel.add("Shooter", "Boost power", () -> boostPower);
        tel.add("Shooter", "Motor power", () -> lastPower);

        tel.addAlert("SHOOTER NOT SPINNING", 1.5,
                () -> targetVelocity > 0 && Math.abs(currentVelocity) < 100);
    }
}
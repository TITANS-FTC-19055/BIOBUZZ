package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.interfaces.Updateable;

@Configurable
public class Intake implements Updateable {

    public enum State {
        INTAKING,
        OUTTAKING,
        SHOOTING,
        STOPPED
    }

    public static double INTAKE_POWER = 1;
    public static double FEED_POWER = 0.45;
    public static double OUTTAKE_POWER = -1.0;


    public static double BLOCKER_BLOCK_POSITION = 0.32;
    public static double BLOCKER_RELEASE_POSITION = 0.04;
    public static boolean blocked = true;

    public static double SENSOR_THRESHOLD_CM = 5.0;

    public static double FULL_CONFIRM_MS = 300;
    public static double BLOCKER_OPEN_MS = 100;     // wait for the blocker before feeding

    private final DcMotor intake1, intake2;
    private final DistanceSensor intakeSensor;
    private final Servo blocker;

    private final ElapsedTime fullTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();

    private State currentState = State.STOPPED;

    private boolean sensorTriggered;
    private boolean isFull;

    public Intake(@NonNull HardwareMap hwmap) {
        intake1 = hwmap.get(DcMotor.class, HardwareConfig.intake);
        intake2 = hwmap.get(DcMotor.class, HardwareConfig.transfer);

        intakeSensor = hwmap.get(DistanceSensor.class, HardwareConfig.intake_sensor);

        blocker = hwmap.get(Servo.class, HardwareConfig.blocker);

        intake1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake1.setDirection(DcMotorSimple.Direction.REVERSE);

        intake1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        blocker.setPosition(BLOCKER_BLOCK_POSITION);
    }

    public Command toggleIntaking(){
        if(currentState == State.STOPPED){
            return intake();
        } else {
            return stop();
        }
    }

    public Command toggleFeed(){
        if(currentState == State.SHOOTING){
            return feed();
        } else {
            return stop();
        }
    }

    public void startFeed(){
        intake1.setPower(FEED_POWER + FEED_POWER * 0.20);
        intake2.setPower(FEED_POWER);
        currentState = State.SHOOTING;
    }

    public void stopFeed(){
        intake1.setPower(0);
        intake2.setPower(0);
        currentState = State.STOPPED;
    }

    public Command toggleOuttake(){
        if(currentState == State.STOPPED){
            return outtake();
        } else {
            return stop();
        }
    }

    public Command intake() {
        return infinite(() -> {
            run(State.INTAKING, INTAKE_POWER);
        })
                .until(this::isStorageFull)
                .setEnd(interrupted -> halt())
                .requiring(this);
    }

    public Command outtake() {
        return infinite(() -> {
            run(State.OUTTAKING, OUTTAKE_POWER);
        })
                .setEnd(interrupted -> halt())
                .requiring(this);
    }

    public Command feed() {
        return infinite(() -> {
            run(State.SHOOTING, FEED_POWER);
        })
                .setEnd(interrupted -> halt())
                .requiring(this);
    }

    public Command stop() {
        return instant(this::halt).requiring(this);
    }

    private void run(State state, double pow) {
        if(currentState != state){
            currentState = state;
            stateTimer.reset();
            blocker.setPosition(state == State.SHOOTING
                    ? BLOCKER_RELEASE_POSITION
                    : BLOCKER_BLOCK_POSITION);
        }

        boolean blockerOpening = state == State.SHOOTING && stateTimer.milliseconds() < BLOCKER_OPEN_MS;

        if(state != State.SHOOTING){
            intake1.setPower(pow);
            intake2.setPower(pow);
        } else {
            intake1.setPower(blockerOpening ? 0 : (pow + 0.2 * pow));
            intake2.setPower(blockerOpening ? 0 : pow);
        }
    }

    private void halt() {
        intake1.setPower(0);
        intake2.setPower(0);
        blocker.setPosition(BLOCKER_BLOCK_POSITION);
        currentState = State.STOPPED;
    }

    public Command toggleBlocker(){
        return instant(this::block);
    }
    public void block(){
        if(blocked){
            blocker.setPosition(BLOCKER_RELEASE_POSITION);
        } else {
            blocker.setPosition(BLOCKER_BLOCK_POSITION);
        }
        blocked = !blocked;
    }

    public void setPower(double intakePower, double outtakePower){
        INTAKE_POWER = intakePower;
        OUTTAKE_POWER = outtakePower;
    }

    @Override
    public void update() {
        double intakeCm = intakeSensor.getDistance(DistanceUnit.CM);
        sensorTriggered = intakeCm < SENSOR_THRESHOLD_CM;

        if(!sensorTriggered) fullTimer.reset();

        isFull = fullTimer.milliseconds() > FULL_CONFIRM_MS;
    }

    public boolean isStorageFull() { return isFull; }

    public void debug(Telemetry t){
        t.addData("sensor cm", intakeSensor.getDistance(DistanceUnit.CM));
        t.addData("sensor triggered", sensorTriggered);
        t.addData("is full", isStorageFull());
        t.addData("state", currentState);
    }
}
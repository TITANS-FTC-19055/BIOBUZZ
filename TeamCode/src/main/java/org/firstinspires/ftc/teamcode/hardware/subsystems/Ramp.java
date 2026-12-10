package org.firstinspires.ftc.teamcode.hardware.subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;

import androidx.annotation.NonNull;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.telemetry.RobotTelemetry;

@Configurable
public class Ramp {

    private enum State {
        UP,
        DOWN
    }

    private final Servo rightServo;
    private final Servo leftServo;

    static public double RIGHT_UP_POSITION = 0.5;
    static public double RIGHT_DOWN_POSITION = 0.0;
    static public double LEFT_UP_POSITION = 0.0;
    static public double LEFT_DOWN_POSITION = 0.5;

    private Ramp.State currentState = State.UP;

    public Ramp(@NonNull HardwareMap hwmap){
        rightServo = hwmap.get(Servo.class, HardwareConfig.ramp1);
        leftServo = hwmap.get(Servo.class, HardwareConfig.ramp2);

        setPosition(RIGHT_UP_POSITION, LEFT_UP_POSITION);
    }

    public Command toggleRamp(){
        if(currentState == State.UP){
            return lowerRamp();
        } else {
            return raiseRamp();
        }
    }

    public Command lowerRamp(){
        return instant(() -> {
            setPosition(RIGHT_DOWN_POSITION, LEFT_DOWN_POSITION);
            currentState = State.DOWN;
        });
    }

    public Command raiseRamp(){
        return instant(() -> {
            setPosition(RIGHT_UP_POSITION, LEFT_UP_POSITION);
            currentState = State.UP;
        });
    }

    private void setPosition(double right, double left){
        rightServo.setPosition(right);
        leftServo.setPosition(left);
    }

    public boolean isRampUp() {return currentState == State.UP;}
    public boolean isRampDown() {return currentState == State.DOWN;}

    public void setupTelemetry(RobotTelemetry tel) {
        tel.add("Intake", "Ramp state", () -> currentState);
    }
}

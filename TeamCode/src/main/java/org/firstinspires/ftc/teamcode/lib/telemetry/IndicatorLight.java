package org.firstinspires.ftc.teamcode.lib.telemetry;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class IndicatorLight {
    public enum Color {
        OFF(0.0), RED(0.279), YELLOW(0.388), GREEN(0.500), BLUE(0.611);

        private final double position;
        Color(double position) { this.position = position; }
    }

    private final Servo servo;
    private Color color = Color.OFF;
    private boolean blinking = false;

    public IndicatorLight(HardwareMap hardwareMap, String name) {
        servo = hardwareMap.get(Servo.class, name);
    }

    public void setColor(Color color) {
        this.color = color;
        blinking = false;
    }

    public void blink(Color color) {
        this.color = color;
        blinking = true;
    }

    public void off() {
        setColor(Color.OFF);
    }

    // call every loop
    public void update() {
        boolean dark = blinking && (System.currentTimeMillis() / 300) % 2 == 1;
        servo.setPosition(dark ? Color.OFF.position : color.position);
    }
}

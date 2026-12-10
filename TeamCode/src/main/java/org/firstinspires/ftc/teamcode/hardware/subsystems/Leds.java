package org.firstinspires.ftc.teamcode.hardware.subsystems;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.interfaces.Updateable;
import org.firstinspires.ftc.teamcode.lib.telemetry.IndicatorLight;

public class Leds implements Updateable {
    public final IndicatorLight shootLed;
    public final IndicatorLight intakeLed;

    public Leds(@NonNull HardwareMap hardwareMap) {
        shootLed = new IndicatorLight(hardwareMap, HardwareConfig.shootLed);
        intakeLed = new IndicatorLight(hardwareMap, HardwareConfig.intakeLed);
    }


    @Override
    public void update() {
        shootLed.update();
        intakeLed.update();
    }
}

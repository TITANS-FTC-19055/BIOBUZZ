package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.control.Controller;
import org.firstinspires.ftc.teamcode.lib.telemetry.IndicatorLight;

@TeleOp
public class TestTel extends OpMode {
    IndicatorLight light;
    Controller controller1;

    @Override
    public void init() {
        light = new IndicatorLight(hardwareMap, HardwareConfig.intakeLed);
        controller1 = new Controller(gamepad1);
    }

    @Override
    public void loop() {
        controller1.update();

        if(controller1.dpadRight.isPressed()) light.setColor(IndicatorLight.Color.RED);
        if(controller1.dpadUp.isPressed()) light.setColor(IndicatorLight.Color.BLUE);
        if(controller1.dpadLeft.isPressed()) light.blink(IndicatorLight.Color.YELLOW);
        if(controller1.dpadDown.isPressed()) light.off();

        if(controller1.circle.isPressed()) gamepad1.rumbleBlips(1);
        if(controller1.square.isPressed()) gamepad1.rumbleBlips(2);

        light.update();
    }
}

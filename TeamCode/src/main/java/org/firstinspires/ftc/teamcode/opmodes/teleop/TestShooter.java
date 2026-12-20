package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.lib.control.Controller;

@TeleOp
@Configurable
public class TestShooter extends OpMode {
    Controller controller;
    DcMotor motor;

    public static double target = 0;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotor.class, HardwareConfig.launch1);
        controller = new Controller(gamepad1);
    }

    @Override
    public void loop() {
        controller.update();

        motor.setPower(target);

    }
}

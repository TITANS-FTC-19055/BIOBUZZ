package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.lib.control.Controller;


@TeleOp
public class Test extends OpMode {
    Controller controller1;
    Controller controller2;
    Robot robot;

    @Override
    public void init() {
        Scheduler.reset();

        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        robot = new Robot(hardwareMap, telemetry);
        robot.setGamepads(gamepad1, gamepad2);

        controller1 = new Controller(gamepad1);
        controller2 = new Controller(gamepad2);
    }

    @Override
    public void loop() {
        controller1.update();
        controller2.update();

        /// CONTROLLER 1
        robot.driveFieldCentric(controller1.leftStickY, controller1.leftStickX, -controller1.rightStickX);

        if(controller1.square.isPressed()) robot.toggleIntake();

        if(controller1.cross.isPressed()) robot.toggleShoot();

        if(controller1.isLeftTriggerPressed()) robot.toggleRamp();

        /// CONTROLLER 2
        if(controller2.square.isPressed()) robot.toggleReversing();

        if(controller2.bumperRight.isPressed()) robot.nextTelemetryPage();

        if(controller2.bumperLeft.isPressed()) robot.previousTelemetryPage();



        Scheduler.execute();

        robot.update();
    }

    @Override
    public void stop(){
        Scheduler.reset();
    }
}


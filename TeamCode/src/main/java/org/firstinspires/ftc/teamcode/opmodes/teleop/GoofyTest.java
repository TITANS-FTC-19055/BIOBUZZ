package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.Robot;
import org.firstinspires.ftc.teamcode.lib.control.Controller;


@TeleOp
public class GoofyTest extends OpMode {
    Controller controller1;
    Controller controller2;
    Robot robot;

    static PoseFactory factory = PoseFactory.degrees();
    public static Pose startPose1 = factory.of((142.0 - 3.251203401820866), (142.0 - 2.313452592984898), 180.0);
    public static Pose startPose2 = factory.of((142.0 - 3.251203401820866), (0 + 2.313452592984898), 180.0);
    public static Pose startPose3 = factory.of((0.0 + 3.251203401820866), (0 + 2.313452592984898), 0.0);
    public static Pose startPose4 = factory.of((0.0 + 3.251203401820866), (142.0 - 2.313452592984898), 0.0);
    public static Pose currentStartPose = null;

    boolean fieldCentric = true;

    @Override
    public void init() {
        Scheduler.reset();

        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        robot = new Robot(hardwareMap);

        controller1 = new Controller(gamepad1);
        controller2 = new Controller(gamepad2);


    }

    @Override
    public void init_loop(){
        controller1.update();

        if(controller1.dpadUp.isPressed()) setStartPose(startPose1);
        if(controller1.dpadDown.isPressed()) setStartPose(startPose2);
        if(controller1.dpadRight.isPressed()) setStartPose(startPose4);
        if(controller1.dpadLeft.isPressed()) setStartPose(startPose3);

        telemetry.addData("Pose", currentStartPose.toString());

        telemetry.update();
    }

    public void setStartPose(Pose pose){
        currentStartPose = pose;
        robot.follower.setPose(currentStartPose);
    }

    @Override
    public void loop() {
        controller1.update();
        controller2.update();

        /// CONTROLLER 1
        if(fieldCentric) {
            robot.driveFieldCentric(controller1.leftStickY, controller1.leftStickX, -controller1.rightStickX);
        } else {
            robot.driveRobotCentric(-controller1.leftStickY, -controller1.leftStickX, -controller1.rightStickX);
        }

        if(controller1.square.isPressed()) robot.toggleIntake();

        if(controller1.triangle.isPressed()) robot.toggleReversing();

        if(controller1.cross.isPressed()) robot.toggleGoofyShoot();

        if(controller1.circle.isPressed()) robot.faceTarget();

        if(controller1.isRightTriggerDown()) {
            robot.intake.startFeed();
        } else {
            robot.intake.stopFeed();
        }

        /// CONTROLLER 2

        if(controller2.cross.isPressed()) fieldCentric = !fieldCentric;

        Scheduler.execute();

        robot.update();

        robot.debug(telemetry);
        telemetry.addLine("--------------------------------------------------");
        telemetry.addData("Field centric", fieldCentric);

        telemetry.update();
    }

    @Override
    public void stop(){
        Scheduler.reset();
    }
}


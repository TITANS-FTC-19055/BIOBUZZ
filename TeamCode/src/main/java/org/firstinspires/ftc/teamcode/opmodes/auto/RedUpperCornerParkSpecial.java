package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.hardware.OpModeStorage;
import org.firstinspires.ftc.teamcode.hardware.Robot;

@Autonomous
public class RedUpperCornerParkSpecial extends OpMode {

    Robot robot;


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(144-134.531, 144-60, 90);
    private final Pose point1 = poseFactory.of(144-134.531, 144-20, 90);

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    private Command autoRoutine() {
        return sequential(
                follow(robot.follower, path1())
        );
    }



    @Override
    public void init() {
        Scheduler.reset();

        robot = new Robot(hardwareMap, start);
    }

    @Override
    public void start(){
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        robot.update();
        Scheduler.execute();

        telemetry.addData("X", robot.follower.pose().x());
        telemetry.addData("Y", robot.follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(robot.follower.pose().heading()));
        telemetry.addData("Follower Mode", robot.follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autoEndPose = robot.follower.pose();
    }
}

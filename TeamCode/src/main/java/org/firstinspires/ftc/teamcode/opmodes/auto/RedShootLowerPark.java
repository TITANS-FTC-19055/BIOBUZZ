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
public class RedShootLowerPark extends OpMode {

    Robot robot;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(144-84, 144-135.12, 90);
    private final Pose point1 = poseFactory.of(144-131.3064, 144-44.9523, 90);
    private final Pose point1Control1 = poseFactory.of(144-126.7856, 144-118.7028, 0);

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).constant(point1);
    }

    private Command autoRoutine() {
        return sequential(
                robot.autoShoot(5000), follow(robot.follower, path1())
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

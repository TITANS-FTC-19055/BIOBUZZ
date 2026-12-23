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
import org.firstinspires.ftc.teamcode.lib.control.Controller;
import org.firstinspires.ftc.teamcode.lib.motion.RobotPoseFactory;
import org.firstinspires.ftc.teamcode.lib.telemetry.Selector;

@Autonomous
public class Park extends OpMode {
    Robot robot;
    Controller controller;

    /// TELEMETRY
    Selector<Corner> corner;

    /// POSES
    private final RobotPoseFactory factory = new RobotPoseFactory(PoseFactory.degrees());
    enum Corner {
        LEFT_CORNER,
        RIGHT_CORNER
    }

    private final Pose leftCorner = factory.of(132, 24, 270);
    private final Pose rightCorner = factory.of(132, 50, 270);
    private final Pose startPose = factory.of(144, 60, 270);

    public Path path() {
        switch (corner.get()) {
            case LEFT_CORNER:
                return Paths.line(startPose, leftCorner).constant(leftCorner);
            case RIGHT_CORNER:
                return Paths.line(startPose, rightCorner).constant(rightCorner);
        }
        return null;
    }

    private Command autoRoutine() {
        return sequential(
                follow(robot.follower, path())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new Robot(hardwareMap, telemetry, startPose);

        corner = robot.telemetry.addSelector("Corner", Corner.values());
    }

    @Override
    public void init_loop() {
        robot.telemetry.updateInit(gamepad1);
    }

    @Override
    public void start(){
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        robot.update();
        Scheduler.execute();
    }

    @Override
    public void stop()       {
        OpModeStorage.autoEndPose = robot.follower.pose();
    }
}
